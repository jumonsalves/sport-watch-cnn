import asyncio
import json
import logging
import os
import time
from collections import deque
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Deque, Dict, Set

import paho.mqtt.client as mqtt
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from pydantic import BaseModel

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
)
logger = logging.getLogger("telemetry")

MQTT_HOST = os.getenv("MQTT_HOST", "127.0.0.1")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))
MQTT_TOPIC_DATA = os.getenv("MQTT_TOPIC_DATA", "esp32/telemetry")
MQTT_TOPIC_STATUS = os.getenv("MQTT_TOPIC_STATUS", "esp32/status")
MQTT_TOPIC_OLED_CMD = os.getenv("MQTT_TOPIC_OLED_CMD", "esp32/cmd/oled")
HISTORY_SIZE = int(os.getenv("HISTORY_SIZE", "300"))  # 60 s a 5 Hz

STATIC_DIR = Path(__file__).parent / "static"


class OledCommand(BaseModel):
    cmd: str  # "screen" | "text" | "clear"
    value: Any = None


class TelemetryHub:
    def __init__(self) -> None:
        self.clients: Set[WebSocket] = set()
        self.history: Deque[Dict[str, Any]] = deque(maxlen=HISTORY_SIZE)
        self.mqtt_connected: bool = False
        self.device_status: str = "offline"
        self.last_seen: float | None = None
        self.loop: asyncio.AbstractEventLoop | None = None

    async def register(self, ws: WebSocket) -> None:
        await ws.accept()
        self.clients.add(ws)
        await ws.send_json(
            {
                "type": "init",
                "mqtt_connected": self.mqtt_connected,
                "device_status": self.device_status,
                "last_seen": self.last_seen,
                "history": list(self.history),
            }
        )

    def unregister(self, ws: WebSocket) -> None:
        self.clients.discard(ws)

    async def broadcast(self, message: Dict[str, Any]) -> None:
        if not self.clients:
            return
        dead: list[WebSocket] = []
        for ws in list(self.clients):
            try:
                await ws.send_json(message)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    def dispatch_from_thread(self, message: Dict[str, Any]) -> None:
        if self.loop and self.loop.is_running():
            asyncio.run_coroutine_threadsafe(self.broadcast(message), self.loop)


hub = TelemetryHub()
mqtt_client = mqtt.Client(
    mqtt.CallbackAPIVersion.VERSION2,
    client_id="opi-telemetry-web",
)


def on_mqtt_connect(
    client: mqtt.Client,
    userdata: Any,
    flags: Any,
    reason_code: Any,
    properties: Any,
) -> None:
    if reason_code == 0:
        logger.info("Conectado a Mosquitto en %s:%s", MQTT_HOST, MQTT_PORT)
        hub.mqtt_connected = True
        client.subscribe([(MQTT_TOPIC_DATA, 0), (MQTT_TOPIC_STATUS, 1)])
        hub.dispatch_from_thread(
            {
                "type": "status",
                "mqtt_connected": True,
                "device_status": hub.device_status,
                "last_seen": hub.last_seen,
            }
        )
    else:
        logger.warning("Error al conectar a Mosquitto: %s", reason_code)


def on_mqtt_disconnect(
    client: mqtt.Client,
    userdata: Any,
    disconnect_flags: Any,
    reason_code: Any,
    properties: Any,
) -> None:
    logger.warning("Desconectado de Mosquitto (reason=%s)", reason_code)
    hub.mqtt_connected = False
    hub.dispatch_from_thread(
        {
            "type": "status",
            "mqtt_connected": False,
            "device_status": hub.device_status,
            "last_seen": hub.last_seen,
        }
    )


def on_mqtt_message(
    client: mqtt.Client,
    userdata: Any,
    msg: mqtt.MQTTMessage,
) -> None:
    payload_str = msg.payload.decode("utf-8", errors="replace").strip()

    if msg.topic == MQTT_TOPIC_STATUS:
        hub.device_status = payload_str.lower() or "unknown"
        hub.last_seen = time.time()
        logger.info("Estado del dispositivo: %s", hub.device_status)
        hub.dispatch_from_thread(
            {
                "type": "status",
                "mqtt_connected": hub.mqtt_connected,
                "device_status": hub.device_status,
                "last_seen": hub.last_seen,
            }
        )
        return

    if msg.topic == MQTT_TOPIC_DATA:
        try:
            data = json.loads(payload_str)
        except json.JSONDecodeError:
            logger.warning("JSON inválido recibido: %s", payload_str)
            return

        now = time.time()
        sample = {
            "hr": float(data.get("hr", 0.0)),
            "temp": float(data.get("temp", 0.0)),
            "speed": float(data.get("speed", 0.0)),
            "activity": str(data.get("activity", "wait")),
            "conf": float(data.get("conf", 0.0)),
            "source": str(data.get("source", "esp32-s3")),
            "ts": float(data.get("ts", now)),
        }
        hub.last_seen = now
        if hub.device_status != "online":
            hub.device_status = "online"
        hub.history.append(sample)
        hub.dispatch_from_thread(
            {
                "type": "telemetry",
                "data": sample,
                "device_status": hub.device_status,
                "mqtt_connected": hub.mqtt_connected,
            }
        )


@asynccontextmanager
async def lifespan(app: FastAPI):
    hub.loop = asyncio.get_running_loop()
    mqtt_client.on_connect = on_mqtt_connect
    mqtt_client.on_disconnect = on_mqtt_disconnect
    mqtt_client.on_message = on_mqtt_message
    mqtt_client.reconnect_delay_set(min_delay=1, max_delay=10)
    mqtt_client.connect_async(MQTT_HOST, MQTT_PORT, keepalive=30)
    mqtt_client.loop_start()
    logger.info("Servidor FastAPI iniciado; esperando broker MQTT en %s:%s", MQTT_HOST, MQTT_PORT)
    try:
        yield
    finally:
        mqtt_client.loop_stop()
        mqtt_client.disconnect()


app = FastAPI(title="Orange Pi ESP32-S3 Telemetry & OLED Control", lifespan=lifespan)


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(STATIC_DIR / "index.html")


@app.get("/api/health")
async def health() -> Dict[str, Any]:
    return {
        "mqtt_connected": hub.mqtt_connected,
        "device_status": hub.device_status,
        "last_seen": hub.last_seen,
        "buffered_samples": len(hub.history),
        "connected_clients": len(hub.clients),
    }


@app.post("/api/oled")
async def send_oled_command(body: OledCommand) -> Dict[str, Any]:
    if not hub.mqtt_connected:
        raise HTTPException(status_code=503, detail="Broker MQTT no conectado")

    cmd = body.cmd.strip().lower()
    if cmd == "screen":
        screen_num = int(body.value) if body.value is not None else 1
        if screen_num not in (1, 2):
            raise HTTPException(status_code=400, detail="screen debe ser 1 o 2")
        payload = {"cmd": "screen", "value": screen_num}
    elif cmd == "text":
        text = str(body.value or "").strip()[:48]
        if not text:
            raise HTTPException(status_code=400, detail="El texto no puede estar vacío")
        payload = {"cmd": "text", "value": text}
    elif cmd == "clear":
        payload = {"cmd": "clear"}
    else:
        raise HTTPException(status_code=400, detail="Comando no soportado (usa screen, text o clear)")

    payload_json = json.dumps(payload, ensure_ascii=True)
    info = mqtt_client.publish(MQTT_TOPIC_OLED_CMD, payload=payload_json, qos=1)
    if info.rc != mqtt.MQTT_ERR_SUCCESS:
        raise HTTPException(status_code=500, detail="No se pudo publicar en MQTT")

    logger.info("Comando OLED enviado -> %s: %s", MQTT_TOPIC_OLED_CMD, payload_json)
    return {"ok": True, "topic": MQTT_TOPIC_OLED_CMD, "payload": payload}


@app.websocket("/ws/dashboard")
async def ws_dashboard(ws: WebSocket) -> None:
    await hub.register(ws)
    try:
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        hub.unregister(ws)
    except Exception:
        hub.unregister(ws)
