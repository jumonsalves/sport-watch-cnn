#!/usr/bin/env python3
"""
RESWATCH TUI - Cuadrícula 2x2 con gráficas reales de línea (ejes X/Y + trazo Braille)
y panel de Actividad Predicha + Confianza, más control remoto de la OLED.

Cuadrícula:
  1. Ritmo Cardíaco (BPM)        | 2. Velocidad (km/h)
  3. Temperatura (°C)            | 4. Actividad Predicha + Confianza

Ejecutar dentro del contenedor telemetry-web:
  docker exec -it telemetry-web python3 tui.py
"""

import json
import os
import select
import sys
import termios
import time
import tty
from collections import deque
from typing import Deque, List

import paho.mqtt.client as mqtt
from rich import box
from rich.align import Align
from rich.console import Console
from rich.layout import Layout
from rich.live import Live
from rich.panel import Panel
from rich.text import Text

MQTT_HOST = os.getenv("MQTT_HOST", "mosquitto")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))
TOPIC_DATA = os.getenv("MQTT_TOPIC_DATA", "esp32/telemetry")
TOPIC_STATUS = os.getenv("MQTT_TOPIC_STATUS", "esp32/status")
TOPIC_OLED = os.getenv("MQTT_TOPIC_OLED_CMD", "esp32/cmd/oled")

# Bits Unicode Braille: fila 0..3, columna 0..1
BRAILLE_BITS = (
    (0x01, 0x08),
    (0x02, 0x10),
    (0x04, 0x20),
    (0x40, 0x80),
)

BIG_ACT = {
    "rest": [
        "█▀▀█ █▀▀ █▀▀ ▀█▀",
        "█▄▄▀ █▀▀ ▀▀█  █ ",
        "▀  ▀ ▀▀▀ ▀▀▀  ▀ ",
    ],
    "walk": [
        "█  █ █▀▀█ █   █ █",
        "█▄▄█ █▄▄█ █   █▀▄",
        "▀  ▀ ▀  ▀ ▀▀▀ ▀ ▀",
    ],
    "run": [
        "█▀▀█ █  █ █▀▀▄",
        "█▄▄▀ █  █ █  █",
        "▀  ▀ ▀▀▀▀ ▀  ▀",
    ],
    "bike": [
        "█▀▀▄ ▀█▀ █ █ █▀▀",
        "█▀▀▄  █  █▀▄ █▀▀",
        "▀▀▀  ▀▀▀ ▀ ▀ ▀▀▀",
    ],
    "static": [
        "█▀▀ ▀█▀ █▀▀█ ▀█▀ ▀█▀ █▀▀",
        "▀▀█  █  █▄▄█  █   █  █  ",
        "▀▀▀  ▀  ▀  ▀  ▀  ▀▀▀ ▀▀▀",
    ],
    "wait": [
        "█  █ █▀▀█ ▀█▀ ▀█▀",
        "█▄▄█ █▄▄█  █   █ ",
        "▀  ▀ ▀  ▀ ▀▀▀  ▀ ",
    ],
}


def draw_line_braille(grid: List[List[int]], x0: int, y0: int, x1: int, y1: int) -> None:
    """Traza una línea continua entre (x0, y0) y (x1, y1) en subpíxeles Braille."""
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    max_y = len(grid) * 4 - 1
    max_x = len(grid[0]) * 2 - 1

    while True:
        if 0 <= x0 <= max_x and 0 <= y0 <= max_y:
            grid[y0 // 4][x0 // 2] |= BRAILLE_BITS[y0 % 4][x0 % 2]
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy


def render_line_chart(
    values: List[float],
    width: int,
    height: int,
    default_min: float,
    default_max: float,
    color: str,
    decimals: int = 1,
) -> Text:
    """Gráfica real de línea con eje Y numérico, eje X y curva Braille continua."""
    y_label_w = 7
    plot_cols = max(12, width - y_label_w - 2)
    plot_rows = max(4, height - 1)  # 1 fila reservada para el eje X
    px_w = plot_cols * 2
    px_h = plot_rows * 4

    if values:
        vmin = min(default_min, min(values))
        vmax = max(default_max, max(values))
        span = max(vmax - vmin, 1.0)
        vmin -= span * 0.10
        vmax += span * 0.10
    else:
        vmin, vmax = default_min, default_max

    grid = [[0 for _ in range(plot_cols)] for _ in range(plot_rows)]

    if len(values) >= 2:
        tail = values[-px_w:]
        n = len(tail)
        pts = []
        for i, v in enumerate(tail):
            x = int(round((i / max(n - 1, 1)) * (px_w - 1)))
            norm = (v - vmin) / max(vmax - vmin, 1e-6)
            norm = max(0.0, min(1.0, norm))
            y = int(round((1.0 - norm) * (px_h - 1)))
            pts.append((x, y))

        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            draw_line_braille(grid, x0, y0, x1, y1)
    elif len(values) == 1:
        norm = max(0.0, min(1.0, (values[0] - vmin) / max(vmax - vmin, 1e-6)))
        y = int(round((1.0 - norm) * (px_h - 1)))
        x = px_w - 1
        grid[y // 4][x // 2] |= BRAILLE_BITS[y % 4][x % 2]

    out = Text()
    mid_row = plot_rows // 2
    for r in range(plot_rows):
        if r == 0:
            lbl = f"{vmax:>{y_label_w - 1}.{decimals}f} ┤"
        elif r == mid_row:
            vmid = (vmax + vmin) / 2.0
            lbl = f"{vmid:>{y_label_w - 1}.{decimals}f} ┤"
        elif r == plot_rows - 1:
            lbl = f"{vmin:>{y_label_w - 1}.{decimals}f} ┤"
        else:
            lbl = " " * (y_label_w - 1) + " │"

        out.append(lbl, style="dim")
        line = "".join(chr(0x2800 | cell) for cell in grid[r])
        out.append(line, style=color)
        out.append("\n")

    # Eje X inferior
    out.append(" " * (y_label_w - 1) + " └" + "─" * plot_cols, style="dim")
    return out


class TuiState:
    def __init__(self) -> None:
        self.hr: Deque[float] = deque(maxlen=240)
        self.spd: Deque[float] = deque(maxlen=240)
        self.tmp: Deque[float] = deque(maxlen=240)
        self.arrivals: Deque[float] = deque(maxlen=60)
        self.activity: str = "wait"
        self.conf: float = 0.0
        self.source: str = "--"
        self.mqtt_ok: bool = False
        self.device_status: str = "offline"
        self.paused: bool = False
        self.last_cmd_msg: str = "Listo (teclas: 1, 2, t, c, p, q)"
        self.input_mode: bool = False
        self.input_buffer: str = ""
        self.active_screen: int = 1
        self.oled_text: str = ""


state = TuiState()
client = mqtt.Client(
    mqtt.CallbackAPIVersion.VERSION2,
    client_id=f"opi-reswatch-tui-{os.getpid()}",
)


def on_connect(c, userdata, flags, reason_code, properties):
    if reason_code == 0:
        state.mqtt_ok = True
        c.subscribe([(TOPIC_DATA, 0), (TOPIC_STATUS, 1)])


def on_disconnect(c, userdata, disconnect_flags, reason_code, properties):
    state.mqtt_ok = False


def on_message(c, userdata, msg):
    raw = msg.payload.decode("utf-8", errors="replace").strip()
    if msg.topic == TOPIC_STATUS:
        state.device_status = raw.lower() or "offline"
        return
    if msg.topic == TOPIC_DATA and not state.paused:
        try:
            d = json.loads(raw)
        except json.JSONDecodeError:
            return
        state.hr.append(float(d.get("hr", 0.0)))
        state.spd.append(float(d.get("speed", 0.0)))
        state.tmp.append(float(d.get("temp", 0.0)))
        state.activity = str(d.get("activity", "wait")).lower()
        state.conf = float(d.get("conf", 0.0))
        state.source = str(d.get("source", "esp32-s3"))
        state.device_status = "online"
        state.arrivals.append(time.monotonic())


def send_oled_cmd(payload: dict) -> None:
    if not state.mqtt_ok:
        state.last_cmd_msg = "Error: broker MQTT desconectado"
        return
    data = json.dumps(payload, ensure_ascii=True)
    client.publish(TOPIC_OLED, payload=data, qos=1)
    state.last_cmd_msg = f"OLED <- {data}"


def calc_hz() -> float:
    now = time.monotonic()
    while state.arrivals and now - state.arrivals[0] > 2.0:
        state.arrivals.popleft()
    return len(state.arrivals) / 2.0


def build_chart_panel(
    title: str,
    values: List[float],
    unit: str,
    color: str,
    border_style: str,
    default_min: float,
    default_max: float,
    cell_w: int,
    cell_h: int,
    decimals: int = 1,
) -> Panel:
    if values:
        cur = values[-1]
        vmin = min(values)
        vmax = max(values)
        subtitle = (
            f"[bold {color}]{cur:.{decimals}f} {unit}[/]  "
            f"[dim]min:{vmin:.{decimals}f} max:{vmax:.{decimals}f}[/]"
        )
    else:
        subtitle = f"[dim]-- {unit}[/]"

    chart = render_line_chart(values, cell_w, cell_h, default_min, default_max, color, decimals)
    return Panel(
        chart,
        title=f"[bold {color}]{title}[/]",
        title_align="left",
        subtitle=subtitle,
        subtitle_align="right",
        border_style=border_style,
        box=box.ROUNDED,
        padding=(0, 1),
    )


def build_activity_panel() -> Panel:
    act = state.activity if state.activity in BIG_ACT else "wait"
    act_colors = {
        "rest": "bright_green",
        "walk": "bright_cyan",
        "run": "bright_red",
        "bike": "bright_magenta",
        "static": "dark_orange",
        "wait": "bright_black",
    }
    col = act_colors.get(act, "bright_magenta")
    pct = int(round(max(0.0, min(1.0, state.conf)) * 100))
    bar_len = 24
    filled = int(round((pct / 100.0) * bar_len))
    bar = "█" * filled + "░" * (bar_len - filled)

    oled_state = f"Texto: \"{state.oled_text}\"" if state.oled_text else f"Pantalla {state.active_screen}"

    body = Text(justify="center")
    body.append("\n")
    for line in BIG_ACT[act]:
        body.append(line + "\n", style=f"bold {col}")
    body.append("\n")
    body.append(f"Confianza: ", style="dim")
    body.append(f"{pct}%\n", style=f"bold {col}")
    body.append(f"[{bar}]\n\n", style=col)
    body.append(f"OLED activa: ", style="dim")
    body.append(oled_state, style="bold white")

    return Panel(
        Align.center(body, vertical="middle"),
        title="[bold magenta]4. ACTIVIDAD PREDICHA (IA)[/]",
        title_align="left",
        subtitle=f"[dim]{state.source}[/]",
        subtitle_align="right",
        border_style="magenta",
        box=box.ROUNDED,
        padding=(0, 1),
    )


def build_view(console: Console) -> Layout:
    term_w = console.size.width
    term_h = console.size.height

    layout = Layout()
    layout.split_column(
        Layout(name="header", size=3),
        Layout(name="row1", ratio=1),
        Layout(name="row2", ratio=1),
        Layout(name="footer", size=3),
    )
    layout["row1"].split_row(
        Layout(name="hr_panel", ratio=1),
        Layout(name="speed_panel", ratio=1),
    )
    layout["row2"].split_row(
        Layout(name="temp_panel", ratio=1),
        Layout(name="act_panel", ratio=1),
    )

    mqtt_badge = "[bold green]● MQTT[/]" if state.mqtt_ok else "[bold red]● MQTT[/]"
    dev_badge = "[bold green]● ESP32 ONLINE[/]" if state.device_status == "online" else "[bold red]● ESP32 OFFLINE[/]"
    hz = calc_hz()
    pause_tag = " [bold yellow][PAUSADO][/]" if state.paused else ""

    hdr = Text.from_markup(
        f" [bold cyan]RESWATCH MONITOR[/]{pause_tag}  │  {mqtt_badge}  {dev_badge}  │  [dim]{hz:.1f} Hz[/]"
    )
    layout["header"].update(Panel(hdr, border_style="bright_black", box=box.ROUNDED, padding=(0, 1)))

    # Tamaño interno de cada celda de la cuadrícula 2x2
    cell_w = max(22, (term_w // 2) - 4)
    cell_h = max(5, ((term_h - 6) // 2) - 2)

    layout["hr_panel"].update(
        build_chart_panel(
            "1. RITMO CARDIACO",
            list(state.hr),
            "BPM",
            "bright_red",
            "red",
            50.0,
            135.0,
            cell_w,
            cell_h,
            decimals=0,
        )
    )
    layout["speed_panel"].update(
        build_chart_panel(
            "2. VELOCIDAD",
            list(state.spd),
            "km/h",
            "bright_cyan",
            "cyan",
            0.0,
            15.0,
            cell_w,
            cell_h,
            decimals=1,
        )
    )
    layout["temp_panel"].update(
        build_chart_panel(
            "3. TEMPERATURA",
            list(state.tmp),
            "°C",
            "bright_yellow",
            "yellow",
            25.0,
            39.0,
            cell_w,
            cell_h,
            decimals=1,
        )
    )
    layout["act_panel"].update(build_activity_panel())

    if state.input_mode:
        ftr = Text.from_markup(
            f" [bold cyan]Texto para OLED:[/] {state.input_buffer}[blink]▌[/]   "
            f"[dim](Enter: enviar · Esc: cancelar)[/]"
        )
        border = "cyan"
    else:
        ftr = Text.from_markup(
            " [bold cyan][1][/] Pant.1  [bold cyan][2][/] Pant.2  "
            "[bold cyan][t][/] Texto OLED  [bold cyan][c][/] Quitar texto  "
            "[bold cyan][p][/] Pausa  [bold cyan][q][/] Salir   │  "
            f"[dim]{state.last_cmd_msg}[/]"
        )
        border = "bright_black"

    layout["footer"].update(Panel(ftr, border_style=border, box=box.ROUNDED, padding=(0, 1)))
    return layout


def handle_key(ch: str) -> bool:
    if state.input_mode:
        if ch in ("\r", "\n"):
            txt = state.input_buffer.strip()
            if txt:
                state.oled_text = txt[:48]
                send_oled_cmd({"cmd": "text", "value": state.oled_text})
            state.input_buffer = ""
            state.input_mode = False
        elif ch == "\x1b":
            state.input_buffer = ""
            state.input_mode = False
            state.last_cmd_msg = "Entrada cancelada"
        elif ch in ("\x7f", "\b"):
            state.input_buffer = state.input_buffer[:-1]
        elif ch.isprintable() and len(state.input_buffer) < 48:
            state.input_buffer += ch
        return True

    low = ch.lower()
    if low == "q":
        return False
    elif ch == "1":
        state.active_screen = 1
        state.oled_text = ""
        send_oled_cmd({"cmd": "screen", "value": 1})
    elif ch == "2":
        state.active_screen = 2
        state.oled_text = ""
        send_oled_cmd({"cmd": "screen", "value": 2})
    elif low == "t":
        state.input_mode = True
        state.input_buffer = ""
    elif low == "c":
        state.oled_text = ""
        send_oled_cmd({"cmd": "clear"})
    elif low == "p":
        state.paused = not state.paused
        state.last_cmd_msg = "Gráficas pausadas" if state.paused else "Gráficas reanudadas"
    return True


def main() -> None:
    console = Console()
    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    client.reconnect_delay_set(min_delay=1, max_delay=5)
    client.connect_async(MQTT_HOST, MQTT_PORT, keepalive=15)
    client.loop_start()

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        with Live(build_view(console), console=console, refresh_per_second=10, screen=True) as live:
            running = True
            while running:
                rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
                if rlist:
                    ch = sys.stdin.read(1)
                    running = handle_key(ch)
                live.update(build_view(console))
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()
