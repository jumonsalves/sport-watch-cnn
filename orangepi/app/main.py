import asyncio
import json
import logging
import os
import time
from collections import deque
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Deque, Dict, List, Set

import paho.mqtt.client as mqtt
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from pydantic import BaseModel

from trainer import CLASSES, ModelTrainer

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
MQTT_TOPIC_MODEL_CMD = os.getenv("MQTT_TOPIC_MODEL_CMD", "esp32/cmd/model")
HISTORY_SIZE = int(os.getenv("HISTORY_SIZE", "300"))  # 60 s a 5 Hz
DATA_DIR = Path(os.getenv("DATA_DIR", str(Path(__file__).parent / "data")))

STATIC_DIR = Path(__file__).parent / "static"
trainer = ModelTrainer(DATA_DIR)


class OledCommand(BaseModel):
    cmd: str  # "screen" | "text" | "clear"
    value: Any = None


class RecordStartRequest(BaseModel):
    label: str


class ScheduleRequest(BaseModel):
    interval_minutes: int  # 0 = Manual, 15, 60, 360, 1440


class TelemetryHub:
    def __init__(self) -> None:
        self.clients: Set[WebSocket] = set()
        self.history: Deque[Dict[str, Any]] = deque(maxlen=HISTORY_SIZE)
        self.mqtt_connected: bool = False
        self.device_status: str = "offline"
        self.last_seen: float | None = None
        self.esp32_model_ver: int | None = None
        self.loop: asyncio.AbstractEventLoop | None = None

        # Grabación supervisada a 2 Hz
        self.rec_active: bool = False
        self.rec_label: str = "walk"
        self.rec_last_ts: float = 0.0
        self.rec_buffer: List[Dict[str, Any]] = []

    def ml_payload(self) -> Dict[str, Any]:
        st = trainer.get_status()
        st["esp32_model_ver"] = self.esp32_model_ver
        st["rec_active"] = self.rec_active
        st["rec_label"] = self.rec_label
        st["rec_session_rows"] = len(self.rec_buffer)
        return st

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
                "ml": self.ml_payload(),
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


def publish_model_notification(model_ver: int, size_bytes: int) -> bool:
    if not hub.mqtt_connected:
        return False
    payload = json.dumps(
        {
            "ver": int(model_ver),
            "url": "/api/model/latest.bin",
            "size": int(size_bytes),
        },
        ensure_ascii=True,
    )
    info = mqtt_client.publish(MQTT_TOPIC_MODEL_CMD, payload=payload, qos=1)
    logger.info("Notificación de modelo enviada -> %s: %s", MQTT_TOPIC_MODEL_CMD, payload)
    return info.rc == mqtt.MQTT_ERR_SUCCESS


async def run_training_and_notify(force: bool = False) -> Dict[str, Any]:
    res = await asyncio.to_thread(trainer.train, force)
    if res.get("ok"):
        pushed = publish_model_notification(res["model_ver"], res["size_bytes"])
        res["mqtt_pushed"] = pushed
    await hub.broadcast({"type": "ml_status", "ml": hub.ml_payload()})
    return res


async def scheduler_loop() -> None:
    while True:
        await asyncio.sleep(20)
        try:
            st = trainer.get_status()
            interval = int(st.get("interval_minutes", 0))
            if interval <= 0 or st.get("is_training"):
                continue
            last_ts = st.get("last_train_ts") or 0.0
            if (time.time() - float(last_ts)) >= interval * 60:
                if int(st.get("new_rows_pending", 0)) >= 10:
                    logger.info("Disparando reentrenamiento periódico (%d min)...", interval)
                    await run_training_and_notify(force=False)
        except asyncio.CancelledError:
            break
        except Exception as exc:
            logger.warning("Error en scheduler_loop: %s", exc)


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
        model_ver = data.get("model_ver")
        if model_ver is not None:
            try:
                hub.esp32_model_ver = int(model_ver)
            except (TypeError, ValueError):
                pass

        sample = {
            "hr": float(data.get("hr", 0.0)),
            "temp": float(data.get("temp", 0.0)),
            "speed": float(data.get("speed", 0.0)),
            "activity": str(data.get("activity", "wait")),
            "conf": float(data.get("conf", 0.0)),
            "model_ver": hub.esp32_model_ver,
            "source": str(data.get("source", "esp32-s3")),
            "ts": float(data.get("ts", now)),
        }
        hub.last_seen = now
        if hub.device_status != "online":
            hub.device_status = "online"
        hub.history.append(sample)

        # Grabación supervisada a 2 Hz (cada 0.5 s) si está activa y hay pulso válido
        rec_added = False
        if hub.rec_active and sample["hr"] > 0.0 and (now - hub.rec_last_ts) >= 0.48:
            hub.rec_last_ts = now
            hub.rec_buffer.append(
                {
                    "t_ms": int(now * 1000),
                    "hr_bpm": sample["hr"],
                    "corr": 0.80,
                    "temp_c": sample["temp"],
                    "speed_kmh": sample["speed"],
                    "gps_fix": 1,
                    "label": hub.rec_label,
                }
            )
            rec_added = True

        msg_out: Dict[str, Any] = {
            "type": "telemetry",
            "data": sample,
            "device_status": hub.device_status,
            "mqtt_connected": hub.mqtt_connected,
            "esp32_model_ver": hub.esp32_model_ver,
        }
        if rec_added:
            msg_out["rec_session_rows"] = len(hub.rec_buffer)
        hub.dispatch_from_thread(msg_out)


@asynccontextmanager
async def lifespan(app: FastAPI):
    hub.loop = asyncio.get_running_loop()
    mqtt_client.on_connect = on_mqtt_connect
    mqtt_client.on_disconnect = on_mqtt_disconnect
    mqtt_client.on_message = on_mqtt_message
    mqtt_client.reconnect_delay_set(min_delay=1, max_delay=10)
    mqtt_client.connect_async(MQTT_HOST, MQTT_PORT, keepalive=30)
    mqtt_client.loop_start()

    # Si no existe model_latest.bin pero existe dataset_base.csv, entrenar v1 inicial
    if not trainer.latest_bin.exists() and trainer.base_csv.exists():
        asyncio.create_task(run_training_and_notify(force=True))

    sched_task = asyncio.create_task(scheduler_loop())
    logger.info("Servidor FastAPI iniciado; esperando broker MQTT en %s:%s", MQTT_HOST, MQTT_PORT)
    try:
        yield
    finally:
        sched_task.cancel()
        mqtt_client.loop_stop()
        mqtt_client.disconnect()


app = FastAPI(title="RESWATCH MPU Telemetry, ML Trainer & OLED Control", lifespan=lifespan)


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
        "esp32_model_ver": hub.esp32_model_ver,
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


# =====================================================
#       ENDPOINTS DE GRABACION SUPERVISADA Y ML
# =====================================================

@app.get("/api/ml/status")
async def get_ml_status() -> Dict[str, Any]:
    return hub.ml_payload()


@app.post("/api/record/start")
async def start_recording(body: RecordStartRequest) -> Dict[str, Any]:
    lbl = body.label.strip().lower()
    if lbl not in CLASSES:
        raise HTTPException(status_code=400, detail=f"Etiqueta inválida. Usa: {CLASSES}")
    hub.rec_label = lbl
    hub.rec_buffer = []
    hub.rec_last_ts = 0.0
    hub.rec_active = True
    await hub.broadcast({"type": "ml_status", "ml": hub.ml_payload()})
    return {"ok": True, "ml": hub.ml_payload()}


@app.post("/api/record/stop")
async def stop_recording() -> Dict[str, Any]:
    hub.rec_active = False
    saved = trainer.append_extra_rows(hub.rec_buffer)
    hub.rec_buffer = []
    await hub.broadcast({"type": "ml_status", "ml": hub.ml_payload()})
    return {"ok": True, "saved_rows": saved, "ml": hub.ml_payload()}


@app.post("/api/record/discard_last")
async def discard_last_session() -> Dict[str, Any]:
    if hub.rec_active:
        hub.rec_active = False
        hub.rec_buffer = []
        await hub.broadcast({"type": "ml_status", "ml": hub.ml_payload()})
        return {"ok": True, "removed_rows": 0, "ml": hub.ml_payload()}
    removed = trainer.discard_last_session()
    await hub.broadcast({"type": "ml_status", "ml": hub.ml_payload()})
    return {"ok": True, "removed_rows": removed, "ml": hub.ml_payload()}


@app.post("/api/ml/schedule")
async def set_ml_schedule(body: ScheduleRequest) -> Dict[str, Any]:
    trainer.set_interval(body.interval_minutes)
    await hub.broadcast({"type": "ml_status", "ml": hub.ml_payload()})
    return {"ok": True, "ml": hub.ml_payload()}


@app.post("/api/ml/retrain")
async def trigger_retrain() -> Dict[str, Any]:
    res = await run_training_and_notify(force=True)
    return {"ml": hub.ml_payload(), **res}


@app.post("/api/ml/push")
async def push_current_model() -> Dict[str, Any]:
    st = trainer.get_status()
    if not st["has_model_bin"]:
        raise HTTPException(status_code=404, detail="No hay model_latest.bin entrenado aún")
    ok = publish_model_notification(st["model_ver"], st["model_bin_bytes"])
    if not ok:
        raise HTTPException(status_code=503, detail="Broker MQTT no conectado")
    return {"ok": True, "model_ver": st["model_ver"]}


@app.get("/api/model/latest.bin")
async def download_latest_model() -> FileResponse:
    if not trainer.latest_bin.exists():
        raise HTTPException(status_code=404, detail="Modelo aún no entrenado")
    return FileResponse(
        trainer.latest_bin,
        media_type="application/octet-stream",
        filename="model.bin",
    )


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
