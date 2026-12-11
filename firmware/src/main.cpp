/*
 * RESWATCH Completo v2 (5 Clases + GPS Anti-Deriva + 5 Hz MQTT + Control OLED)
 * Plataforma: PlatformIO / ESP32-S3 (PCB propia)
 *
 * Incluye:
 *   - MAX30102 a 50 Hz (IIR 0.5-2.5 Hz + Autocorrelación 4 s con máximo local)
 *   - GPS Quectel L80-R con EASY ($PMTK869,1,1*35) y filtro anti-deriva (SAT>=5, HDOP<=2.8)
 *   - DS18B20 no bloqueante (solo telemetría/pantalla, excluido de la IA)
 *   - OLED SSD1306 128x64 en I2C1 con botón BOOT local + control remoto MQTT
 *   - Red neuronal MLP 5 clases en C++ puro (include/activity_nn.h): rest, walk, run, bike, static
 *   - Telemetría MQTT a 5 Hz (esp32/telemetry) + LWT (esp32/status) + comandos OLED (esp32/cmd/oled)
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <TinyGPSPlus.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "MAX30105.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include "activity_nn.h"

// =====================================================
//               CONFIGURACION WI-FI / MQTT
// =====================================================

const char* WIFI_SSID    = "TU_RED_WIFI_2_4GHZ";
const char* WIFI_PASS    = "TU_PASSWORD_WIFI";
const char* MQTT_HOST    = "192.168.1.50"; // IP de tu Orange Pi Zero 2W
const int   MQTT_PORT    = 1883;
const char* TOPIC_DATA   = "esp32/telemetry";
const char* TOPIC_STATUS = "esp32/status";
const char* TOPIC_OLED   = "esp32/cmd/oled";

// =====================================================
//               CONFIGURACION DE USUARIO
// =====================================================

const int USER_AGE = 0;                   // Si queda en 0, muestra Z-
const int TIMEZONE_OFFSET = -5;           // Colombia = UTC-5
const float SPEED_NOISE_THRESHOLD = 1.5f; // km/h mínimos para filtrar ruido GPS
const uint32_t GPS_MIN_SATS = 5;          // Satélites mínimos para aceptar velocidad
const double GPS_MAX_HDOP = 2.8;          // HDOP máximo para evitar deriva en interiores
const unsigned long GPS_MAX_AGE_MS = 2000;
const uint32_t FINGER_THRESHOLD = 50000;  // Umbral IR para detectar contacto

// =====================================================
//                       PINES
// =====================================================

#define BOOT_BTN_PIN 0

#define GPS_RX 44
#define GPS_TX 43

#define TEMP_PIN 4

#define MAX_SDA 6
#define MAX_SCL 5

#define OLED_SDA 15
#define OLED_SCL 7
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDRESS 0x3C

// =====================================================
//                  INSTANCIAS DE HARDWARE
// =====================================================

TwoWire OLEDWire = TwoWire(1);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &OLEDWire, -1);
bool oledReady = false;

TinyGPSPlus gps;
HardwareSerial GPS(0);

OneWire oneWire(TEMP_PIN);
DallasTemperature tempSensor(&oneWire);

MAX30105 max30102;
bool maxReady = false;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// =====================================================
//         ESTADO DE PANTALLA OLED Y BOTON BOOT
// =====================================================

int activeScreen = 1;           // 1 = Completa, 2 = Actividad + Ícono
bool showingCustomText = false;
char customText[52] = "";

bool lastBtnRaw = HIGH;
bool btnStable = HIGH;
unsigned long lastBtnDebounce = 0;
const unsigned long BTN_DEBOUNCE_MS = 45;

// =====================================================
//               VARIABLES DE SENSORES
// =====================================================

float temperatureC = NAN;
bool tempConversionRunning = false;
unsigned long tempRequestTime = 0;
unsigned long lastTempCycle = 0;
const unsigned long TEMP_PERIOD = 1000;
const unsigned long TEMP_CONVERSION_TIME = 200;

constexpr float PPG_FS_HZ    = 50.0f;
constexpr int   PPG_WIN_SIZE = 200;
constexpr int   PPG_MIN_LAG  = 17;
constexpr int   PPG_MAX_LAG  = 67;
constexpr float PPG_MIN_CORR = 0.35f;

const float HP_A = 0.939101f;
const float LP_A = 0.730403f;

uint32_t lastIR = 0;
float ppgRing[PPG_WIN_SIZE];
int ppgRingIdx = 0;
int ppgCount = 0;

bool ppgFilterInit = false;
float ppgPrevX = 0.0f;
float ppgHp = 0.0f;
float ppgLp1 = 0.0f;
float ppgLp2 = 0.0f;

float filteredBPM = NAN;
float lastCorr = 0.0f;

// =====================================================
//        VENTANA DE IA (10 MUESTRAS A 2 Hz = 5 s)
// =====================================================

// Orden EXACTO coincidente con RESWATCH_IA_for_MCUs.ipynb y activity_nn.h
const char* ACTIVITY_NAMES[5] = {"rest", "walk", "run", "bike", "static"};
constexpr int AI_WINDOW_SIZE = 10;

float winHr[AI_WINDOW_SIZE];
float winSpeed[AI_WINDOW_SIZE];
int winIndex = 0;
int winCount = 0;

const char* currentActivity = "wait";
float currentConfidence = 0.0f;
int lastCandidateCls = -1;
int candidateStreak = 0;
uint32_t lastInferUs = 0;

// =====================================================
//                RED Y TEMPORIZADORES
// =====================================================

bool wifiConnected = false;
bool mqttConnected = false;

unsigned long lastMqttSend = 0;
unsigned long lastAiTick = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastSerialPrint = 0;
unsigned long lastWifiAttempt = 0;
unsigned long lastMqttAttempt = 0;

const unsigned long MQTT_SEND_PERIOD = 200;  // 5 Hz -> gráficas fluidas en web y TUI
const unsigned long AI_TICK_PERIOD   = 500;  // 2 Hz -> ventana de 10 muestras = 5 s
const unsigned long DISPLAY_PERIOD   = 250;  // 4 Hz
const unsigned long SERIAL_PERIOD    = 1000; // 1 Hz

// =====================================================
//             RECEPCION DE COMANDOS MQTT (OLED)
// =====================================================

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, TOPIC_OLED) != 0) return;

  char msg[128];
  unsigned int n = (length < sizeof(msg) - 1) ? length : (sizeof(msg) - 1);
  memcpy(msg, payload, n);
  msg[n] = '\0';

  Serial.printf("[OLED CMD] Recibido: %s\n", msg);

  if (strstr(msg, "\"clear\"")) {
    showingCustomText = false;
    customText[0] = '\0';
    return;
  }

  if (strstr(msg, "\"screen\"")) {
    showingCustomText = false;
    const char* valPtr = strstr(msg, "\"value\"");
    if (valPtr) {
      if (strchr(valPtr, '2')) activeScreen = 2;
      else activeScreen = 1;
    }
    return;
  }

  if (strstr(msg, "\"text\"") || strstr(msg, "\"alert\"")) {
    const char* key = strstr(msg, "\"value\"");
    if (!key) key = strstr(msg, "\"text\"");
    if (key) {
      const char* colon = strchr(key, ':');
      if (colon) {
        const char* q1 = strchr(colon, '"');
        if (q1) {
          q1++;
          const char* q2 = strchr(q1, '"');
          if (q2 && q2 > q1) {
            size_t len = (size_t)(q2 - q1);
            if (len >= sizeof(customText)) len = sizeof(customText) - 1;
            memcpy(customText, q1, len);
            customText[len] = '\0';
            showingCustomText = true;
          }
        }
      }
    }
  }
}

// =====================================================
//               BOTON BOOT LOCAL (GPIO 0)
// =====================================================

void handleBootButton() {
  bool raw = digitalRead(BOOT_BTN_PIN);
  unsigned long now = millis();

  if (raw != lastBtnRaw) {
    lastBtnRaw = raw;
    lastBtnDebounce = now;
  }

  if ((now - lastBtnDebounce) >= BTN_DEBOUNCE_MS && raw != btnStable) {
    btnStable = raw;
    if (btnStable == LOW) {
      if (showingCustomText) {
        showingCustomText = false;
        customText[0] = '\0';
      } else {
        activeScreen = (activeScreen == 1) ? 2 : 1;
      }
      lastDisplayUpdate = 0; // Refresco inmediato
    }
  }
}

// =====================================================
//                     IA EN C++ PURO
// =====================================================

void computeMeanStd(const float* arr, int n, float& mean, float& stddev) {
  float sum = 0.0f;
  for (int i = 0; i < n; i++) sum += arr[i];
  mean = sum / (float)n;

  float varSum = 0.0f;
  for (int i = 0; i < n; i++) {
    float d = arr[i] - mean;
    varSum += d * d;
  }
  stddev = sqrtf(varSum / (float)n);
}

void pushWindowAndPredict(float hrVal, float spdVal, bool hasValidHr) {
  if (!hasValidHr) {
    winCount = 0;
    winIndex = 0;
    lastCandidateCls = -1;
    candidateStreak = 0;
    currentActivity = "wait";
    currentConfidence = 0.0f;
    return;
  }

  winHr[winIndex] = hrVal;
  winSpeed[winIndex] = spdVal;
  winIndex = (winIndex + 1) % AI_WINDOW_SIZE;
  if (winCount < AI_WINDOW_SIZE) winCount++;

  if (winCount >= AI_WINDOW_SIZE) {
    float hrMean, hrStd, spdMean, spdStd;
    computeMeanStd(winHr, AI_WINDOW_SIZE, hrMean, hrStd);
    computeMeanStd(winSpeed, AI_WINDOW_SIZE, spdMean, spdStd);

    float raw[4] = {hrMean, hrStd, spdMean, spdStd};
    float conf = 0.0f;
    uint32_t t0 = micros();
    int cls = activity_nn_predict(raw, &conf);
    lastInferUs = micros() - t0;

    if (cls >= 0 && cls < 5) {
      if (cls == lastCandidateCls) {
        candidateStreak++;
      } else {
        lastCandidateCls = cls;
        candidateStreak = 1;
      }

      // Actualiza inmediatamente si viene de "wait", si conf >= 80% o tras 2 ticks iguales (1 s)
      if (strcmp(currentActivity, "wait") == 0 || conf >= 0.80f || candidateStreak >= 2) {
        currentActivity = ACTIVITY_NAMES[cls];
        currentConfidence = conf;
      }
    }
  }
}

// =====================================================
//          PROCESAMIENTO PPG (IIR + AUTOCORRELACION)
// =====================================================

bool fingerDetected() {
  return (lastIR > FINGER_THRESHOLD);
}

void resetHeartRate() {
  ppgRingIdx = 0;
  ppgCount = 0;
  ppgFilterInit = false;
  ppgPrevX = 0.0f;
  ppgHp = 0.0f;
  ppgLp1 = 0.0f;
  ppgLp2 = 0.0f;
  filteredBPM = NAN;
  lastCorr = 0.0f;
}

void pushPPGSample(uint32_t irValue) {
  float x = (float)irValue;
  if (!ppgFilterInit) {
    ppgPrevX = x;
    ppgHp = 0.0f;
    ppgLp1 = 0.0f;
    ppgLp2 = 0.0f;
    ppgFilterInit = true;
    return;
  }

  ppgHp  = HP_A * (ppgHp + x - ppgPrevX);
  ppgPrevX = x;
  ppgLp1 = LP_A * ppgLp1 + (1.0f - LP_A) * ppgHp;
  ppgLp2 = LP_A * ppgLp2 + (1.0f - LP_A) * ppgLp1;

  ppgRing[ppgRingIdx] = ppgLp2;
  ppgRingIdx = (ppgRingIdx + 1) % PPG_WIN_SIZE;
  if (ppgCount < PPG_WIN_SIZE) ppgCount++;
}

void estimateHRAutocorr() {
  if (!fingerDetected() || ppgCount < PPG_WIN_SIZE) return;

  float w[PPG_WIN_SIZE];
  float mean = 0.0f;
  for (int i = 0; i < PPG_WIN_SIZE; i++) {
    float v = ppgRing[(ppgRingIdx + i) % PPG_WIN_SIZE];
    w[i] = v;
    mean += v;
  }
  mean /= (float)PPG_WIN_SIZE;

  float norm = 0.0f;
  for (int i = 0; i < PPG_WIN_SIZE; i++) {
    w[i] -= mean;
    norm += w[i] * w[i];
  }
  if (norm < 1.0f) return;

  constexpr int NUM_LAGS = PPG_MAX_LAG - PPG_MIN_LAG + 1;
  float r[NUM_LAGS];
  for (int k = 0; k < NUM_LAGS; k++) {
    int lag = PPG_MIN_LAG + k;
    float sum = 0.0f;
    int limit = PPG_WIN_SIZE - lag;
    for (int i = 0; i < limit; i++) {
      sum += w[i] * w[i + lag];
    }
    r[k] = sum / norm;
  }

  int bestIdx = -1;
  float bestVal = -1.0f;
  for (int k = 1; k < NUM_LAGS - 1; k++) {
    if (r[k] > r[k - 1] && r[k] >= r[k + 1] && r[k] > bestVal) {
      bestVal = r[k];
      bestIdx = k;
    }
  }

  if (bestIdx < 0) return;
  lastCorr = bestVal;
  if (bestVal < PPG_MIN_CORR) return;

  float exactLag = (float)(PPG_MIN_LAG + bestIdx);
  float y0 = r[bestIdx - 1];
  float y1 = r[bestIdx];
  float y2 = r[bestIdx + 1];
  float denom = (y0 - 2.0f * y1 + y2);
  if (fabsf(denom) > 1e-6f) {
    exactLag += 0.5f * (y0 - y2) / denom;
  }

  float bpm = (60.0f * PPG_FS_HZ) / exactLag;
  if (bpm >= 45.0f && bpm <= 180.0f) {
    filteredBPM = isnan(filteredBPM) ? bpm : (0.75f * filteredBPM + 0.25f * bpm);
  }
}

// =====================================================
//         LECTURA DE SENSORES Y FILTRO GPS
// =====================================================

void readGPS() {
  while (GPS.available()) {
    gps.encode(GPS.read());
  }
}

bool hasGoodGpsFix() {
  if (!gps.location.isValid() || !gps.speed.isValid()) return false;
  if (gps.speed.age() > GPS_MAX_AGE_MS) return false;
  if (gps.satellites.value() < GPS_MIN_SATS) return false;
  if (gps.hdop.isValid() && gps.hdop.hdop() > GPS_MAX_HDOP) return false;
  return true;
}

float getSpeed() {
  if (!hasGoodGpsFix()) return 0.0f;
  float speed = gps.speed.kmph();
  if (speed < SPEED_NOISE_THRESHOLD) speed = 0.0f;
  return speed;
}

int getLocalHour() {
  if (!gps.time.isValid() || gps.time.age() > 5000) return -1;
  int hour = gps.time.hour() + TIMEZONE_OFFSET;
  if (hour < 0) hour += 24;
  if (hour >= 24) hour -= 24;
  return hour;
}

void readTemperature() {
  unsigned long now = millis();

  if (tempConversionRunning && (now - tempRequestTime >= TEMP_CONVERSION_TIME)) {
    float value = tempSensor.getTempCByIndex(0);
    if (value != DEVICE_DISCONNECTED_C && value > -50.0f && value < 100.0f) {
      temperatureC = value;
    }
    tempConversionRunning = false;
  }

  if (!tempConversionRunning && (now - lastTempCycle >= TEMP_PERIOD)) {
    lastTempCycle = now;
    tempSensor.requestTemperatures();
    tempRequestTime = now;
    tempConversionRunning = true;
  }
}

void readMAX30102() {
  if (!maxReady) return;
  max30102.check();

  int processed = 0;
  while (max30102.available() && processed < 32) {
    lastIR = max30102.getFIFOIR();
    processed++;

    if (lastIR < FINGER_THRESHOLD) {
      resetHeartRate();
      max30102.nextSample();
      continue;
    }

    pushPPGSample(lastIR);
    max30102.nextSample();
  }
}

int getHeartRateZone(float hr) {
  if (USER_AGE <= 0 || isnan(hr)) return 0;
  float pct = hr / (220.0f - (float)USER_AGE);
  if (pct < 0.60f) return 1;
  if (pct < 0.70f) return 2;
  if (pct < 0.80f) return 3;
  if (pct < 0.90f) return 4;
  return 5;
}

// =====================================================
//               ICONOS Y PANTALLAS OLED
// =====================================================

void drawActivityIcon(int cx, int cy, const char* act) {
  if (strcmp(act, "rest") == 0) {
    display.drawCircle(cx, cy, 14, SSD1306_WHITE);
    display.fillRect(cx - 5, cy - 6, 3, 12, SSD1306_WHITE);
    display.fillRect(cx + 2, cy - 6, 3, 12, SSD1306_WHITE);
  } else if (strcmp(act, "walk") == 0) {
    display.fillCircle(cx, cy - 10, 3, SSD1306_WHITE);
    display.drawLine(cx, cy - 7, cx, cy + 3, SSD1306_WHITE);
    display.drawLine(cx, cy - 4, cx - 6, cy + 1, SSD1306_WHITE);
    display.drawLine(cx, cy - 4, cx + 6, cy + 1, SSD1306_WHITE);
    display.drawLine(cx, cy + 3, cx - 5, cy + 13, SSD1306_WHITE);
    display.drawLine(cx, cy + 3, cx + 5, cy + 13, SSD1306_WHITE);
  } else if (strcmp(act, "run") == 0) {
    display.fillCircle(cx + 3, cy - 10, 3, SSD1306_WHITE);
    display.drawLine(cx + 2, cy - 7, cx - 2, cy + 2, SSD1306_WHITE);
    display.drawLine(cx, cy - 4, cx + 8, cy - 1, SSD1306_WHITE);
    display.drawLine(cx, cy - 4, cx - 8, cy, SSD1306_WHITE);
    display.drawLine(cx - 2, cy + 2, cx + 6, cy + 12, SSD1306_WHITE);
    display.drawLine(cx - 2, cy + 2, cx - 9, cy + 9, SSD1306_WHITE);
  } else if (strcmp(act, "bike") == 0) {
    display.drawCircle(cx - 10, cy + 7, 6, SSD1306_WHITE);
    display.drawCircle(cx + 10, cy + 7, 6, SSD1306_WHITE);
    display.drawLine(cx - 10, cy + 7, cx - 2, cy - 2, SSD1306_WHITE);
    display.drawLine(cx - 2, cy - 2, cx + 7, cy - 2, SSD1306_WHITE);
    display.drawLine(cx + 7, cy - 2, cx + 10, cy + 7, SSD1306_WHITE);
    display.drawLine(cx - 10, cy + 7, cx, cy + 7, SSD1306_WHITE);
    display.drawLine(cx, cy + 7, cx + 7, cy - 2, SSD1306_WHITE);
    display.drawLine(cx + 6, cy - 6, cx + 9, cy - 6, SSD1306_WHITE);
  } else if (strcmp(act, "static") == 0) {
    display.fillRect(cx - 13, cy - 8, 4, 16, SSD1306_WHITE);
    display.fillRect(cx - 8,  cy - 5, 3, 10, SSD1306_WHITE);
    display.fillRect(cx - 5,  cy - 2, 10, 4, SSD1306_WHITE);
    display.fillRect(cx + 5,  cy - 5, 3, 10, SSD1306_WHITE);
    display.fillRect(cx + 9,  cy - 8, 4, 16, SSD1306_WHITE);
  } else {
    display.drawLine(cx - 8, cy - 10, cx + 8, cy - 10, SSD1306_WHITE);
    display.drawLine(cx - 8, cy + 10, cx + 8, cy + 10, SSD1306_WHITE);
    display.drawLine(cx - 8, cy - 10, cx + 8, cy + 10, SSD1306_WHITE);
    display.drawLine(cx + 8, cy - 10, cx - 8, cy + 10, SSD1306_WHITE);
  }
}

void drawScreen1() {
  display.setTextSize(1);
  display.setCursor(104, 0);
  if (mqttConnected) display.print("MQ");
  else if (wifiConnected) display.print("WF");
  else display.print("--");

  display.setTextSize(2);
  display.setCursor(22, 0);
  int hour = getLocalHour();
  if (hour >= 0 && gps.time.isValid()) {
    if (hour < 10) display.print("0");
    display.print(hour);
    display.print(":");
    if (gps.time.minute() < 10) display.print("0");
    display.print(gps.time.minute());
  } else {
    display.print("--:--");
  }

  display.setTextSize(1);

  display.setCursor(0, 20);
  display.print("HR   ");
  if (!isnan(filteredBPM) && fingerDetected()) {
    display.print((int)round(filteredBPM));
    display.print(" bpm Z");
    int z = getHeartRateZone(filteredBPM);
    if (z > 0) display.print(z);
    else display.print("-");
  } else {
    display.print("-- bpm");
  }

  display.setCursor(0, 30);
  display.print("ACT  ");
  display.print(currentActivity);
  if (currentConfidence > 0.0f) {
    display.print(" ");
    display.print((int)round(currentConfidence * 100.0f));
    display.print("%");
  }

  display.setCursor(0, 40);
  if (hasGoodGpsFix()) {
    display.printf("SPD  %.1f km/h S:%lu", getSpeed(), (unsigned long)gps.satellites.value());
  } else {
    float hdopVal = gps.hdop.isValid() ? (float)gps.hdop.hdop() : 99.9f;
    display.printf("GPS  S:%lu H:%.1f", (unsigned long)gps.satellites.value(), hdopVal);
  }

  display.setCursor(0, 50);
  display.print("TEMP ");
  if (!isnan(temperatureC)) {
    display.print(temperatureC, 1);
    display.print(" C");
  } else {
    display.print("-- C");
  }
}

void drawScreen2() {
  display.setTextSize(1);
  display.setCursor(0, 0);
  if (!isnan(filteredBPM) && fingerDetected()) {
    display.printf("HR:%d", (int)round(filteredBPM));
  } else {
    display.print("HR:--");
  }

  display.setCursor(52, 0);
  if (hasGoodGpsFix()) {
    display.printf("V:%.1f", getSpeed());
  } else {
    display.printf("S:%lu", (unsigned long)gps.satellites.value());
  }

  display.setCursor(110, 0);
  display.print(mqttConnected ? "MQ" : "--");
  display.drawLine(0, 11, 127, 11, SSD1306_WHITE);

  drawActivityIcon(24, 38, currentActivity);

  display.setTextSize(2);
  display.setCursor(52, 22);
  String actUpper = String(currentActivity);
  actUpper.toUpperCase();
  display.print(actUpper);

  display.setTextSize(1);
  display.setCursor(52, 46);
  if (currentConfidence > 0.0f) {
    display.printf("Conf: %d%%", (int)round(currentConfidence * 100.0f));
  } else {
    display.printf("Ventana %d/10", winCount);
  }
}

void drawCustomTextScreen() {
  display.drawRect(0, 0, 128, 64, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(6, 5);
  display.print("MENSAJE ORANGE PI:");
  display.drawLine(0, 16, 127, 16, SSD1306_WHITE);

  if (strlen(customText) <= 18) {
    display.setTextSize(2);
    display.setCursor(6, 26);
  } else {
    display.setTextSize(1);
    display.setCursor(6, 24);
  }
  display.setTextWrap(true);
  display.print(customText);
}

void updateDisplay() {
  if (!oledReady) return;
  unsigned long now = millis();
  if (now - lastDisplayUpdate < DISPLAY_PERIOD) return;
  lastDisplayUpdate = now;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  if (showingCustomText) {
    drawCustomTextScreen();
  } else if (activeScreen == 2) {
    drawScreen2();
  } else {
    drawScreen1();
  }

  display.display();
}

// =====================================================
//          RED (WI-FI + MQTT 5 Hz) + IA (2 Hz)
// =====================================================

void handleNetwork() {
  unsigned long now = millis();

  if (WiFi.status() == WL_CONNECTED) {
    if (!wifiConnected) {
      wifiConnected = true;
      Serial.printf("[WiFi] Conectado. IP: %s\n", WiFi.localIP().toString().c_str());
    }
  } else {
    wifiConnected = false;
    mqttConnected = false;
    if (now - lastWifiAttempt >= 5000) {
      lastWifiAttempt = now;
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }

  if (!mqtt.connected()) {
    mqttConnected = false;
    if (now - lastMqttAttempt >= 5000) {
      lastMqttAttempt = now;
      if (mqtt.connect("esp32-s3-reswatch", nullptr, nullptr, TOPIC_STATUS, 1, true, "offline")) {
        mqttConnected = true;
        mqtt.publish(TOPIC_STATUS, "online", true);
        mqtt.subscribe(TOPIC_OLED);
        Serial.println("[MQTT] Conectado y suscrito a esp32/cmd/oled");
      }
    }
  } else {
    mqttConnected = true;
    mqtt.loop();
  }
}

void stepAIAndMQTT() {
  unsigned long now = millis();

  // 1. Cada 500 ms (2 Hz): actualizar ventana de 10 muestras de la NN (5 s)
  if (now - lastAiTick >= AI_TICK_PERIOD) {
    lastAiTick = now;
    bool hasValidHr = (!isnan(filteredBPM) && fingerDetected());
    float outHr    = hasValidHr ? filteredBPM : 0.0f;
    float outSpeed = getSpeed(); // Ya devuelve 0.0f si no hay fix válido
    pushWindowAndPredict(outHr, outSpeed, hasValidHr);
  }

  // 2. Cada 200 ms (5 Hz): actualizar HR por autocorrelación y publicar por MQTT
  if (now - lastMqttSend >= MQTT_SEND_PERIOD) {
    lastMqttSend = now;
    estimateHRAutocorr();

    bool hasValidHr = (!isnan(filteredBPM) && fingerDetected());
    float outHr    = hasValidHr ? filteredBPM : 0.0f;
    float outTemp  = !isnan(temperatureC) ? temperatureC : 0.0f;
    float outSpeed = getSpeed();

    if (mqttConnected) {
      char payload[192];
      snprintf(payload, sizeof(payload),
               "{\"hr\":%.1f,\"temp\":%.2f,\"speed\":%.2f,\"activity\":\"%s\",\"conf\":%.2f,\"source\":\"esp32-s3\"}",
               outHr, outTemp, outSpeed, currentActivity, currentConfidence);
      mqtt.publish(TOPIC_DATA, payload);
    }
  }
}

void printSerialStatus() {
  unsigned long now = millis();
  if (now - lastSerialPrint < SERIAL_PERIOD) return;
  lastSerialPrint = now;

  float hdopVal = gps.hdop.isValid() ? (float)gps.hdop.hdop() : 99.9f;
  Serial.printf("IR:%lu | HR:%.1f(c:%.2f) | SPD:%.1f(S:%lu H:%.1f F:%d) | T:%.1f | ACT:%s(%.0f%% %luus) | MQ:%d\n",
                (unsigned long)lastIR,
                (!isnan(filteredBPM) && fingerDetected()) ? filteredBPM : 0.0f,
                lastCorr,
                getSpeed(),
                (unsigned long)gps.satellites.value(),
                hdopVal,
                hasGoodGpsFix() ? 1 : 0,
                !isnan(temperatureC) ? temperatureC : 0.0f,
                currentActivity,
                currentConfidence * 100.0f,
                (unsigned long)lastInferUs,
                mqttConnected ? 1 : 0);
}

// =====================================================
//                     SETUP Y LOOP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== RESWATCH v2 (5 Clases + GPS Anti-Deriva + 5Hz MQTT) ===");

  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);

  GPS.setRxBufferSize(1024);
  GPS.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  delay(200);
  GPS.print("$PMTK869,1,1*35\r\n"); // Habilita modo EASY (predicción de efemérides)
  Serial.println("[OK] GPS L80-R iniciado (EASY + filtro SAT>=5, HDOP<=2.8)");

  tempSensor.begin();
  tempSensor.setResolution(10);
  tempSensor.setWaitForConversion(false);
  tempSensor.requestTemperatures();
  tempConversionRunning = true;
  tempRequestTime = millis();
  Serial.println("[OK] DS18B20 iniciado");

  Wire.begin(MAX_SDA, MAX_SCL, 400000);
  if (max30102.begin(Wire, I2C_SPEED_FAST)) {
    maxReady = true;
    max30102.setup(0x24, 4, 2, 200, 411, 4096);
    max30102.setPulseAmplitudeGreen(0);
    Serial.println("[OK] MAX30102 configurado (50 Hz)");
  } else {
    Serial.println("[ERROR] MAX30102 no detectado");
  }

  OLEDWire.begin(OLED_SDA, OLED_SCL, 400000);
  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    oledReady = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(16, 14);
    display.println("RESWATCH");
    display.setTextSize(1);
    display.setCursor(14, 42);
    display.println("5 Clases + GPS");
    display.display();
    Serial.println("[OK] OLED detectada");
  } else {
    Serial.println("[ERROR] OLED no detectada");
  }

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(256);
  mqtt.setCallback(onMqttMessage);
  mqtt.setKeepAlive(15);
  mqtt.setSocketTimeout(1);

  Serial.println("Sistema listo. BOOT corto cambia pantalla local.");
}

void loop() {
  readGPS();
  readMAX30102();
  readTemperature();
  handleBootButton();
  handleNetwork();
  stepAIAndMQTT();
  updateDisplay();
  printSerialStatus();
}
