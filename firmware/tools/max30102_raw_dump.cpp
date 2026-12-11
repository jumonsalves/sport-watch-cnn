/*
 * Captura RAW del MAX30102 en formato CSV (t_ms,ir_raw) a 50 Hz
 * Útil para:
 *   1. Ver la onda PPG en vivo en el Serial Plotter.
 *   2. Guardar 15-20 segundos de datos en un .csv y calibrar el filtro exacto de BPM.
 *
 * Pega este código en src/main.cpp en PlatformIO, sube y pon el dedo quieto 15-20 s.
 */

#include <Arduino.h>
#include <Wire.h>
#include "MAX30105.h"

#define MAX_SDA 6
#define MAX_SCL 5

MAX30105 max30102;
bool maxReady = false;

void setup() {
  Serial.begin(115200);
  delay(1500);

  Wire.begin(MAX_SDA, MAX_SCL, 400000);
  if (!max30102.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("ERROR: MAX30102 no detectado");
    while (1) delay(1000);
  }

  // 200 Hz / sampleAverage 4 = 50 Hz exactos (mejor resolución temporal para picos PPG)
  // Brillo LED 0x24 (~7 mA, buena relación señal/ruido sin saturar)
  max30102.setup(0x24, 4, 2, 200, 411, 4096);
  max30102.setPulseAmplitudeGreen(0);
  maxReady = true;

  Serial.println("t_ms,ir_raw");
}

void loop() {
  if (!maxReady) return;
  max30102.check();

  int processed = 0;
  while (max30102.available() && processed < 32) {
    uint32_t ir = max30102.getFIFOIR();
    processed++;
    Serial.printf("%lu,%lu\n", millis(), (unsigned long)ir);
    max30102.nextSample();
  }
}
