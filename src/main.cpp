#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "mpu6050_driver.h"
#include "lean_estimator.h"
#include "relay_control.h"
#include "ble_comms.h"

SystemConfig gConfig;
TelemetryData gTelemetry;
SemaphoreHandle_t gMutex = nullptr;

volatile float gPhoneSpeedKmh = 0.0f;
volatile unsigned long gLastSpeedMs = 0;

volatile bool gRequestTareZero = false;
volatile bool gRequestGyroCal  = false;
volatile bool gConfigDirty     = false;
volatile int  gCalNotifyCode   = 0;

volatile bool gRemoteLightsActive = false;
volatile bool gRemoteLeft         = false;
volatile bool gRemoteRight        = false;
volatile unsigned long gLastRemoteLightsMs = 0;

static Mpu6050Driver imu;
static LeanEstimator estimator;
static RelayControl relays;
static BleComms comms;

// ====================================================
// TAREA CORE 1: SENSORIZACIÓN 100 Hz + SALIDA DE RELÉS
// ====================================================
void TaskSensorAndLights(void* pvParameters) {
  (void)pvParameters;

  relays.begin();
  bool mpuOk = imu.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Serial.println(mpuOk ? "[MPU6050] Inicializado OK (DLPF 10Hz) en Core 1." : "[MPU6050] Error I2C (0x68).");

  SystemConfig localCfg;
  if (xSemaphoreTake(gMutex, portMAX_DELAY) == pdTRUE) {
    localCfg = gConfig;
    xSemaphoreGive(gMutex);
  }

  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t periodTicks = pdMS_TO_TICKS(10); // 100 Hz
  unsigned long prevMicros = micros();

  bool tareActive = false;
  double tareSum = 0.0;
  int tareCount = 0;
  unsigned long tareStartMs = 0;

  bool estimatorInitialized = false;
  int bootStableCount = 0;
  int frozenCount = 0;
  float prevAx = 0, prevAy = 0, prevAz = 0, prevGx = 0, prevGy = 0, prevGz = 0;
  unsigned long fallStartMs = 0;
  bool fallCutoff = false;

  for (;;) {
    vTaskDelayUntil(&lastWakeTime, periodTicks);

    unsigned long nowMicros = micros();
    float dt = (nowMicros - prevMicros) * 1e-6f;
    prevMicros = nowMicros;
    if (dt < 0.001f || dt > 0.05f) dt = 0.01f;

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
      localCfg = gConfig;
      xSemaphoreGive(gMutex);
    }

    ImuRawData raw = imu.readScaled(localCfg.gyroBiasX, localCfg.gyroBiasY, localCfg.gyroBiasZ);
    float totalG = sqrtf(raw.ax * raw.ax + raw.ay * raw.ay + raw.az * raw.az);

    bool isStationary = raw.valid &&
                        fabsf(raw.gx) < 3.0f &&
                        fabsf(raw.gy) < 3.0f &&
                        fabsf(raw.gz) < 3.0f &&
                        fabsf(totalG - 1.0f) < 0.12f;

    if (gRequestGyroCal) {
      gRequestGyroCal = false;
      if (!isStationary) {
        gCalNotifyCode = -1;
        Serial.println("[CAL] Rechazada: la moto está en movimiento.");
      } else {
        float bx = 0, by = 0, bz = 0;
        if (imu.calibrateGyroBias(bx, by, bz, 1500)) {
          if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            gConfig.gyroBiasX = bx;
            gConfig.gyroBiasY = by;
            gConfig.gyroBiasZ = bz;
            localCfg = gConfig;
            gConfigDirty = true;
            xSemaphoreGive(gMutex);
          }
          estimator.reset();
          estimatorInitialized = false;
          prevMicros = micros();
          gCalNotifyCode = 2;
          Serial.printf("[CAL] Bias guardado: X=%.2f Y=%.2f Z=%.2f\n", bx, by, bz);
        } else {
          gCalNotifyCode = -1;
        }
      }
    }

    bool isTurning = false;
    float rawAngle = 0.0f;
    float estAngle = 0.0f;
    bool luxL = false, luxR = false;

    // Detección de sensor congelado (50 lecturas idénticas seguidas = bus I2C colgado)
    bool sensorHealthy = raw.valid;
    if (raw.valid) {
      if (raw.ax == prevAx && raw.ay == prevAy && raw.az == prevAz &&
          raw.gx == prevGx && raw.gy == prevGy && raw.gz == prevGz) {
        if (++frozenCount >= 50) sensorHealthy = false;
      } else {
        frozenCount = 0;
        prevAx = raw.ax; prevAy = raw.ay; prevAz = raw.az;
        prevGx = raw.gx; prevGy = raw.gy; prevGz = raw.gz;
      }
    } else {
      frozenCount = 0;
    }

    if (sensorHealthy) {
      if (!estimatorInitialized) {
        estimator.initFromAccel(raw.ay, raw.az);
        estimatorInitialized = true;
      }
      if (bootStableCount < 30) bootStableCount++;

      estAngle = estimator.update(raw, localCfg, dt, isTurning, rawAngle);

      if (gRequestTareZero) {
        gRequestTareZero = false;
        if (!isStationary) {
          tareActive = false;
          gCalNotifyCode = -1;
          Serial.println("[CAL] Tare rechazado: la moto está en movimiento.");
        } else {
          tareActive = true;
          tareSum = 0.0;
          tareCount = 0;
          tareStartMs = millis();
          Serial.println("[CAL] Promediando 0° durante 3 segundos...");
        }
      }

      if (tareActive) {
        if (!isStationary) {
          tareActive = false;
          gCalNotifyCode = -1;
          Serial.println("[CAL] Tare cancelado: la moto se movió.");
        } else {
          tareSum += rawAngle;
          tareCount++;
          if ((millis() - tareStartMs) >= 3000 && tareCount > 0) {
            float avgOffset = (float)(tareSum / tareCount);
            if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
              gConfig.calOffset = avgOffset;
              localCfg = gConfig;
              gConfigDirty = true;
              xSemaphoreGive(gMutex);
            }
            estAngle = 0.0f;
            tareActive = false;
            gCalNotifyCode = 1;
            Serial.printf("[CAL] Tarado a 0° promediado (%d muestras, Offset=%.2f°)\n", tareCount, localCfg.calOffset);
          }
        }
      }

      // Corte por caída real sostenida (> 62° durante más de 1.5 s)
      if (fabsf(estAngle) >= 62.0f) {
        if (fallStartMs == 0) fallStartMs = millis();
        else if (millis() - fallStartMs >= 1500) fallCutoff = true;
      } else {
        fallStartMs = 0;
        if (fabsf(estAngle) < 45.0f) fallCutoff = false;
      }

      if (bootStableCount >= 30 && !fallCutoff) {
        bool speedValid = (millis() - gLastSpeedMs) < 3000;
        relays.update(estAngle, localCfg, gPhoneSpeedKmh, speedValid, luxL, luxR);
      } else {
        relays.forceOff(luxL, luxR);
      }
    } else {
      relays.forceOff(luxL, luxR);
    }

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
      gTelemetry.angleDeg     = estAngle;
      gTelemetry.wxDegS       = raw.gx;
      gTelemetry.totalG       = totalG;
      gTelemetry.tempC        = raw.tempC;
      gTelemetry.lightLeftOn  = luxL;
      gTelemetry.lightRightOn = luxR;
      gTelemetry.isTurning    = isTurning;
      gTelemetry.mpuOk        = sensorHealthy;
      xSemaphoreGive(gMutex);
    }
  }
}

// ====================================================
// TAREA CORE 0: BLE GATT (NimBLE) + NVS + MONITOR SERIE
// ====================================================
void TaskBleAndNvs(void* pvParameters) {
  (void)pvParameters;
  comms.begin();

  for (;;) {
    comms.loop();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Cornet Light V3 BLE (ESP32 Dual-Core) ===");

  gMutex = xSemaphoreCreateMutex();
  comms.loadConfigFromNVS(gConfig);

  xTaskCreatePinnedToCore(TaskSensorAndLights, "TaskSensor", 6144, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(TaskBleAndNvs,       "TaskBle",    8192, nullptr, 1, nullptr, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
