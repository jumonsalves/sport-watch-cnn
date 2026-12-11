/*
 * RESWATCH - Grabador autónomo de Dataset Propio en Flash (LittleFS) v2
 *   - Sin Wi-Fi ni MQTT (radio 2.4 GHz apagada -> mejor señal GPS y menor consumo)
 *   - Control con botón BOOT (GPIO 0) sin filas basura:
 *       * En PAUSA:
 *           - Pulsación CORTA (< 0.8 s): cambia etiqueta (rest / walk / run / bike / static) SIN grabar
 *           - Pulsación LARGA (>= 0.8 s): cuenta regresiva de 3 s y empieza a grabar
 *       * En GRABACION (o cuenta regresiva):
 *           - Un toque corto: detiene la grabación al instante (vuelve a PAUSA)
 *   - Filtro anti-deriva GPS: exige SAT >= 5 y HDOP <= 2.8 para reportar velocidad > 0
 *   - Guarda en /dataset.csv (modo APPEND: conserva sesiones previas al apagar/encender)
 *
 * Comandos por Monitor Serie (115200 baudios) al volver a casa:
 *   DUMP   -> Imprime todo /dataset.csv
 *   INFO   -> Filas, tamaño y espacio libre en Flash
 *   CLEAR  -> Borra /dataset.csv y reinicia cabecera
 */

#include <Arduino.h>
#include <Wire.h>
#include <LittleFS.h>
#include <TinyGPSPlus.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "MAX30105.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =====================================================
//                       PINES
// =====================================================

#define BOOT_BTN_PIN 0 // Botón BOOT (GPIO 0, activo en LOW)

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
//               CONFIGURACION DE CAPTURA
// =====================================================

const float SPEED_NOISE_THRESHOLD = 1.5f;
const uint32_t FINGER_THRESHOLD   = 50000;
const char* DATASET_PATH          = "/dataset.csv";

const char* LABELS[5] = {"rest", "walk", "run", "bike", "static"};
int selectedLabelIdx = 1; // Arranca preseleccionando "walk"

enum RecState {
  STATE_IDLE,
  STATE_COUNTDOWN,
  STATE_RECORDING
};

RecState recState = STATE_IDLE;
unsigned long countdownStartMs = 0;
const unsigned long COUNTDOWN_DURATION_MS = 3000; // 3 segundos antes de grabar

unsigned long totalRowsSaved = 0;
unsigned long sessionRowsSaved = 0;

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

bool fsReady = false;

// =====================================================
//               VARIABLES DE SENSORES
// =====================================================

// Temperatura no bloqueante
float temperatureC = NAN;
bool tempConversionRunning = false;
unsigned long tempRequestTime = 0;
unsigned long lastTempCycle = 0;
const unsigned long TEMP_PERIOD = 1000;
const unsigned long TEMP_CONVERSION_TIME = 200;

// MAX30102 a 50 Hz + Autocorrelación 4 s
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

// Botón BOOT: pulsación corta vs larga (sin falsos disparos)
bool btnPrevReading = HIGH;
bool btnStable = HIGH;
unsigned long btnLastDebounceMs = 0;
unsigned long btnPressStartMs = 0;
bool btnLongTriggered = false;
const unsigned long DEBOUNCE_MS   = 45;
const unsigned long LONG_PRESS_MS = 800; // 0.8 s para iniciar grabación

// Temporizadores
unsigned long lastRecordTick = 0;
unsigned long lastDisplayUpdate = 0;
const unsigned long RECORD_PERIOD  = 500; // 2 Hz
const unsigned long DISPLAY_PERIOD = 200; // 5 Hz (cuenta regresiva fluida)

// =====================================================
//               MANEJO DE FLASH (LittleFS)
// =====================================================

unsigned long countExistingRows() {
  if (!fsReady || !LittleFS.exists(DATASET_PATH)) return 0;
  File f = LittleFS.open(DATASET_PATH, FILE_READ);
  if (!f) return 0;
  unsigned long lines = 0;
  while (f.available()) {
    if (f.read() == '\n') lines++;
  }
  f.close();
  return (lines > 0) ? (lines - 1) : 0;
}

void ensureCsvHeader() {
  if (!fsReady) return;
  if (!LittleFS.exists(DATASET_PATH)) {
    File f = LittleFS.open(DATASET_PATH, FILE_WRITE);
    if (f) {
      f.println("t_ms,hr_bpm,corr,temp_c,speed_kmh,gps_fix,label");
      f.close();
    }
  }
  totalRowsSaved = countExistingRows();
}

void appendRowToFlash(float hr, float corr, float temp, float spd, int gpsFix, const char* label) {
  if (!fsReady) return;
  File f = LittleFS.open(DATASET_PATH, FILE_APPEND);
  if (!f) return;
  f.printf("%lu,%.1f,%.2f,%.2f,%.2f,%d,%s\n",
           millis(), hr, corr, temp, spd, gpsFix, label);
  f.close();
  totalRowsSaved++;
  sessionRowsSaved++;
}

void dumpCsvToSerial() {
  if (!fsReady || !LittleFS.exists(DATASET_PATH)) {
    Serial.println("[INFO] /dataset.csv no existe todavia.");
    return;
  }
  recState = STATE_IDLE;

  File f = LittleFS.open(DATASET_PATH, FILE_READ);
  if (!f) {
    Serial.println("[ERROR] No se pudo leer /dataset.csv");
    return;
  }
  Serial.println("\n=== BEGIN CSV ===");
  while (f.available()) {
    Serial.write(f.read());
  }
  f.close();
  Serial.println("=== END CSV ===\n");
}

void printFsInfo() {
  if (!fsReady) {
    Serial.println("[ERROR] LittleFS no montado");
    return;
  }
  size_t fileSize = 0;
  if (LittleFS.exists(DATASET_PATH)) {
    File f = LittleFS.open(DATASET_PATH, FILE_READ);
    if (f) {
      fileSize = f.size();
      f.close();
    }
  }
  size_t totalBytes = LittleFS.totalBytes();
  size_t usedBytes = LittleFS.usedBytes();
  Serial.printf("[INFO] Filas: %lu | Archivo: %u B | Flash libre: %u / %u KB\n",
                totalRowsSaved,
                (unsigned)fileSize,
                (unsigned)((totalBytes - usedBytes) / 1024),
                (unsigned)(totalBytes / 1024));
}

void clearDataset() {
  if (!fsReady) return;
  recState = STATE_IDLE;
  LittleFS.remove(DATASET_PATH);
  sessionRowsSaved = 0;
  ensureCsvHeader();
  Serial.println("[OK] /dataset.csv reiniciado.");
}

// =====================================================
//          PROCESAMIENTO PPG (50 Hz + AUTOCORR)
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
    filteredBPM = isnan(filteredBPM) ? bpm : (0.65f * filteredBPM + 0.35f * bpm);
  }
}

// =====================================================
//            SENSORES, FILTRO GPS Y BOTON BOOT
// =====================================================

void readGPS() {
  while (GPS.available()) {
    gps.encode(GPS.read());
  }
}

bool hasGoodGpsFix() {
  if (!gps.location.isValid() || !gps.speed.isValid() || gps.speed.age() > 2000) return false;
  if (gps.satellites.value() < 5) return false;
  if (gps.hdop.isValid() && gps.hdop.hdop() > 2.8) return false;
  return true;
}

float getSpeed() {
  if (!hasGoodGpsFix()) return 0.0f;
  float speed = gps.speed.kmph();
  if (speed < SPEED_NOISE_THRESHOLD) speed = 0.0f;
  return speed;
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

void handleBootButton() {
  unsigned long now = millis();
  bool reading = digitalRead(BOOT_BTN_PIN);

  if (reading != btnPrevReading) {
    btnLastDebounceMs = now;
    btnPrevReading = reading;
  }

  if ((now - btnLastDebounceMs) > DEBOUNCE_MS) {
    if (reading != btnStable) {
      btnStable = reading;

      if (btnStable == LOW) {
        // Botón presionado
        btnPressStartMs = now;
        btnLongTriggered = false;

        // Si ya está grabando o en cuenta regresiva, un toque pausa de inmediato
        if (recState == STATE_RECORDING || recState == STATE_COUNTDOWN) {
          recState = STATE_IDLE;
          btnLongTriggered = true; // Evita cambiar etiqueta al soltar
          Serial.printf("[BTN] Grabacion PAUSADA (total filas: %lu)\n", totalRowsSaved);
        }
      } else {
        // Botón soltado: si fue pulsación corta en IDLE -> rotar etiqueta sin grabar
        if (recState == STATE_IDLE && !btnLongTriggered) {
          selectedLabelIdx = (selectedLabelIdx + 1) % 5;
          Serial.printf("[BTN] Etiqueta seleccionada (sin grabar): %s\n", LABELS[selectedLabelIdx]);
        }
      }
    }
  }

  // Detección de pulsación larga mientras sigue presionado en IDLE
  if (btnStable == LOW && recState == STATE_IDLE && !btnLongTriggered) {
    if (now - btnPressStartMs >= LONG_PRESS_MS) {
      btnLongTriggered = true;
      recState = STATE_COUNTDOWN;
      countdownStartMs = now;
      Serial.printf("[BTN] Iniciando grabacion de '%s' en 3 segundos...\n", LABELS[selectedLabelIdx]);
    }
  }
}

void handleSerialCommands() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "DUMP") {
    dumpCsvToSerial();
  } else if (cmd == "INFO") {
    printFsInfo();
  } else if (cmd == "CLEAR") {
    clearDataset();
  } else if (cmd == "STOP" || cmd == "OFF") {
    recState = STATE_IDLE;
    Serial.println("[CMD] Grabacion pausada");
  } else {
    Serial.println("Comandos: DUMP | INFO | CLEAR | STOP");
  }
}

void stepRecord() {
  unsigned long now = millis();

  // Avanzar cuenta regresiva de 3 s
  if (recState == STATE_COUNTDOWN && (now - countdownStartMs >= COUNTDOWN_DURATION_MS)) {
    recState = STATE_RECORDING;
    sessionRowsSaved = 0;
    Serial.printf("[REC] Grabando etiqueta: %s\n", LABELS[selectedLabelIdx]);
  }

  if (now - lastRecordTick < RECORD_PERIOD) return;
  lastRecordTick = now;

  estimateHRAutocorr();

  if (recState != STATE_RECORDING) return;

  bool hasValidHr = (!isnan(filteredBPM) && fingerDetected());
  if (!hasValidHr) return;

  float outHr    = filteredBPM;
  float outTemp  = !isnan(temperatureC) ? temperatureC : 0.0f;
  float outSpeed = getSpeed();
  int gpsFix     = hasGoodGpsFix() ? 1 : 0;

  appendRowToFlash(outHr, lastCorr, outTemp, outSpeed, gpsFix, LABELS[selectedLabelIdx]);
}

void updateDisplay() {
  if (!oledReady) return;
  unsigned long now = millis();
  if (now - lastDisplayUpdate < DISPLAY_PERIOD) return;
  lastDisplayUpdate = now;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Pantalla especial de cuenta regresiva (3... 2... 1...)
  if (recState == STATE_COUNTDOWN) {
    unsigned long elapsed = now - countdownStartMs;
    int secLeft = (elapsed < COUNTDOWN_DURATION_MS)
                      ? (int)((COUNTDOWN_DURATION_MS - elapsed + 999) / 1000)
                      : 1;
    display.drawRect(0, 0, 128, 64, SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(14, 8);
    display.printf("GRABAR: %s", LABELS[selectedLabelIdx]);
    display.setTextSize(3);
    display.setCursor(54, 24);
    display.print(secLeft);
    display.setTextSize(1);
    display.setCursor(16, 52);
    display.print("Acomoda muneca...");
    display.display();
    return;
  }

  // Barra superior: REC invertida o PAUSA con etiqueta seleccionada
  if (recState == STATE_RECORDING) {
    display.fillRect(0, 0, 128, 16, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(4, 4);
    display.printf("REC:%s", LABELS[selectedLabelIdx]);
    display.setCursor(82, 4);
    display.printf("N:%lu", totalRowsSaved);
    display.setTextColor(SSD1306_WHITE);
  } else {
    display.setTextSize(1);
    display.setCursor(0, 4);
    display.printf("SEL:%s", LABELS[selectedLabelIdx]);
    display.setCursor(82, 4);
    display.printf("N:%lu", totalRowsSaved);
    display.drawLine(0, 15, 127, 15, SSD1306_WHITE);
  }

  display.setTextSize(1);

  // HR + correlación
  display.setCursor(0, 20);
  if (!isnan(filteredBPM) && fingerDetected()) {
    display.printf("HR  : %d bpm (c:%.2f)", (int)round(filteredBPM), lastCorr);
  } else if (fingerDetected()) {
    display.printf("HR  : calib %d%%", (ppgCount * 100) / PPG_WIN_SIZE);
  } else {
    display.print("HR  : sin contacto");
  }

  // Velocidad + Satélites / HDOP
  display.setCursor(0, 32);
  if (hasGoodGpsFix()) {
    display.printf("SPD : %.1f [S:%lu]", getSpeed(), (unsigned long)gps.satellites.value());
  } else {
    float hdopVal = gps.hdop.isValid() ? (float)gps.hdop.hdop() : 99.9f;
    display.printf("GPS : S:%lu H:%.1f", (unsigned long)gps.satellites.value(), hdopVal);
  }

  // Temperatura
  display.setCursor(0, 44);
  if (!isnan(temperatureC)) {
    display.printf("TEMP: %.1f C", temperatureC);
  } else {
    display.print("TEMP: -- C");
  }

  // Ayuda contextual abajo
  display.setCursor(0, 55);
  if (recState == STATE_RECORDING) {
    display.printf("Toque=PAUSA (+%lu)", sessionRowsSaved);
  } else {
    display.print("Corto=Etq | Largo=REC");
  }

  display.display();
}

// =====================================================
//                     SETUP Y LOOP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== RESWATCH Grabador v2 (Corta/Larga + 3s + Filtro GPS) ===");

  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);

  if (LittleFS.begin(true)) {
    fsReady = true;
    ensureCsvHeader();
    printFsInfo();
  } else {
    Serial.println("[ERROR] No se pudo montar LittleFS");
  }

  GPS.setRxBufferSize(1024);
  GPS.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  GPS.print("$PMTK869,1,1*35\r\n"); // Habilita EASY (predicción de efemérides)

  tempSensor.begin();
  tempSensor.setResolution(10);
  tempSensor.setWaitForConversion(false);
  tempSensor.requestTemperatures();
  tempConversionRunning = true;
  tempRequestTime = millis();

  Wire.begin(MAX_SDA, MAX_SCL, 400000);
  if (max30102.begin(Wire, I2C_SPEED_FAST)) {
    maxReady = true;
    max30102.setup(0x24, 4, 2, 200, 411, 4096);
    max30102.setPulseAmplitudeGreen(0);
  }

  OLEDWire.begin(OLED_SDA, OLED_SCL, 400000);
  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    oledReady = true;
  }

  Serial.println("Listo. BOOT corto=elegir | BOOT largo(0.8s)=grabar tras 3s | Toque=pausar.");
}

void loop() {
  readGPS();
  readMAX30102();
  readTemperature();
  handleBootButton();
  handleSerialCommands();
  stepRecord();
  updateDisplay();
}
