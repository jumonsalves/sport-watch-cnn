# RESWATCH — Wearable con IA Embebida (ESP32-S3) y Control Inalámbrico desde MPU (Orange Pi Zero 2W)

**RESWATCH** es un sistema embebido completo de monitoreo biométrico y reconocimiento de actividad física en tiempo real desarrollado para los **Miniproyectos 1 y 2** de Sistemas Embebidos:

- **Miniproyecto 1 (MCU / PCB propia):** Wearable basado en **ESP32-S3** soldado en PCB propia con sensores **MAX30102** (pulso PPG), **Quectel L80-R** (GNSS/velocidad), **DS18B20** (temperatura) y pantalla **OLED SSD1306**, adquisición autónoma de datos en Flash (`LittleFS`) y una red neuronal MLP (`4 -> 16 -> 16 -> 5`) exportada a C++ puro (`activity_nn.h`).
- **Miniproyecto 2 (MPU / Control inalámbrico):** Plataforma en **Orange Pi Zero 2W** (Ubuntu ARM64 + Docker Compose) con broker **MQTT Mosquitto**, backend **FastAPI + WebSockets**, dashboard web 100% offline, interfaz TUI en terminal (`tui.py` con gráficas Braille) y CLI Bash (`oled_cli.sh`) para visualizar telemetría a **5 Hz** y controlar remotamente la pantalla OLED del wearable.

---

## Estructura del Repositorio

```text
reswatch/
├── firmware/
│   ├── platformio.ini                      # Configuración PlatformIO (ESP32-S3, USB CDC, LittleFS)
│   ├── src/main.cpp                        # Firmware completo: DSP PPG, GPS anti-deriva, IA 5 clases, MQTT 5 Hz y OLED
│   ├── include/secrets.example.h           # Plantilla de credenciales Wi-Fi/MQTT
│   └── tools/
│       ├── reswatch_dataset_recorder.cpp   # Grabador autónomo en LittleFS controlado por botón BOOT
│       └── max30102_raw_dump.cpp           # Utilidad de captura PPG cruda a 50 Hz para calibración FFT
├── orangepi/
│   ├── docker-compose.yml                  # Stack Mosquitto (:1883) + FastAPI (:8000)
│   ├── mosquitto/config/mosquitto.conf
│   ├── oled_cli.sh                         # Control rápido de la OLED por terminal
│   └── app/
│       ├── Dockerfile
│       ├── requirements.txt
│       ├── main.py                         # Servidor FastAPI + WebSocket (/ws/dashboard) + REST (/api/oled)
│       ├── tui.py                          # Monitor terminal 2x2 con gráficas Braille
│       └── static/index.html               # Dashboard web 100% offline (2x2 / lista, zoom, export CSV, control OLED)
├── ml/
│   ├── RESWATCH_IA_for_MCUs.ipynb          # Notebook de Colab: ventanas 5 s, Keras MLP, TFLite y export a activity_nn.h
│   └── datasets/
│       ├── reswatch_dataset_5clases_clean.csv  # Dataset unificado limpio (3,606 filas, 5 clases)
│       ├── data_rest_static_clean.csv
│       ├── data_walk_bike_clean.csv
│       └── data_run_clean.csv
├── docs/
│   ├── infografia_miniproyecto1_reswatch.pdf
│   └── infografia_miniproyecto2_reswatch.pdf
└── .gitignore
```

---

## Hardware y Pinout (ESP32-S3 en PCB Propia)

| Periférico | Bus / Protocolo | Pines ESP32-S3 | Notas Técnicas |
| :--- | :--- | :--- | :--- |
| **MAX30102 (PPG)** | `I2C0` (400 kHz) | `SDA=GPIO 6`, `SCL=GPIO 5` | 50 Hz (`200 Hz / avg 4`), filtro IIR `0.5–2.5 Hz` + autocorrelación 4 s |
| **OLED SSD1306 (128×64)** | `I2C1` (400 kHz) | `SDA=GPIO 15`, `SCL=GPIO 7` | Dirección `0x3C`, bus independiente del MAX30102 |
| **GPS Quectel L80-R** | `UART0` (9600 bps) | `RX=GPIO 44`, `TX=GPIO 43` | Modo `EASY™` (`$PMTK869,1,1*35`), respaldo `V_BCKP` 3.3 V, antena L1 RHCP |
| **DS18B20** | `OneWire` (10-bit) | `GPIO 4` | Lectura no bloqueante a 1 Hz (excluido de la IA por autocalentamiento de PCB) |
| **Botón `BOOT`** | GPIO | `GPIO 0` | Cambio de pantalla local (firmware final) o etiquetado/grabación (recorder) |

---

## Modelo de IA Embebida (5 Clases)

- **Clases (`ACTIVITY_NAMES`):** `0: rest`, `1: walk`, `2: run`, `3: bike`, `4: static`.
- **Entradas (ventanas de 10 muestras = 5 s a 2 Hz):** `[hr_mean, hr_std, speed_mean, speed_std]`.
- **Arquitectura:** `Input(4) → Dense(16, ReLU) → Dense(16, ReLU) → Dense(5, Softmax)` con `StandardScaler`.
- **Dataset propio curado (`reswatch_dataset_5clases_clean.csv`):** **3,606 filas** limpias (`612 rest`, `737 walk`, `452 run`, `1,287 bike`, `518 static`).
- **Despliegue sin dependencias:** exportado desde `ml/RESWATCH_IA_for_MCUs.ipynb` a C++ puro (`activity_nn.h`, ~2 KB Flash, inferencia en **21–26 µs** en el ESP32-S3).

---

## Puesta en Marcha Rápida

### 1. Entrenar / generar `activity_nn.h`
1. Abre `ml/RESWATCH_IA_for_MCUs.ipynb` en Google Colab.
2. Sube `ml/datasets/reswatch_dataset_5clases_clean.csv` cuando lo solicite la primera celda y ejecuta todo el notebook.
3. Descarga `activity_nn.h` y cópialo en `firmware/include/activity_nn.h`.

### 2. Compilar y flashear el ESP32-S3 (PlatformIO)
1. Edita `WIFI_SSID`, `WIFI_PASS` y `MQTT_HOST` en `firmware/src/main.cpp` (no subas tus credenciales reales al repositorio).
2. Compila y sube desde la carpeta `firmware/`:
   ```bash
   pio run -t upload
   pio device monitor
   ```

### 3. Levantar el servidor en la Orange Pi Zero 2W
Copia la carpeta `orangepi/` a la Orange Pi y ejecuta:
```bash
cd orangepi
docker compose up -d --build
```
- **Dashboard Web (LAN):** `http://<IP_ORANGE_PI>:8000`
- **TUI en terminal:**
  ```bash
  docker compose exec telemetry-web python tui.py
  ```
- **Control OLED por CLI:**
  ```bash
  ./oled_cli.sh screen 2
  ./oled_cli.sh text "HOLA DESDE MPU"
  ./oled_cli.sh clear
  ```

---

## Protocolo MQTT

- **`esp32/telemetry`** *(MCU → MPU, 5 Hz)*: `{"hr":72.4,"temp":31.50,"speed":0.00,"activity":"rest","conf":0.98,"source":"esp32-s3"}`
- **`esp32/status`** *(Last Will, retenido)*: `"online"` / `"offline"`
- **`esp32/cmd/oled`** *(MPU → MCU)*:
  - `{"cmd":"screen","value":1}` — Vista completa (hora, HR, actividad, velocidad, temperatura)
  - `{"cmd":"screen","value":2}` — Vista IA (HR, velocidad, ícono vectorial y confianza %)
  - `{"cmd":"text","value":"..."}` — Mensaje remoto enmarcado en la OLED
  - `{"cmd":"clear"}` — Vuelve a la pantalla activa
