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
volatile bool gClearTempTable  = false;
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

static int tempToBin(float tempC) {
  int idx = (int)lroundf((tempC - TEMP_BIN_MIN) / TEMP_BIN_STEP);
  if (idx < 0) idx = 0;
  if (idx >= TEMP_BIN_COUNT) idx = TEMP_BIN_COUNT - 1;
  return idx;
}

static bool evalTempTable(const SystemConfig& cfg, float smoothTempC,
                          float& outBx, float& outBy, float& outBz, int& outCount) {
  int count = 0;
  float minT = 1e6f, maxT = -1e6f;
  int lowIdx = -1, highIdx = -1;
  float lowT = -1e6f, highT = 1e6f;

  for (int i = 0; i < TEMP_BIN_COUNT; i++) {
    if (!cfg.tempTable[i].valid) continue;
    float t = cfg.tempTable[i].tempC;
    count++;
    if (t < minT) minT = t;
    if (t > maxT) maxT = t;
    if (t <= smoothTempC && t >= lowT) {
      lowT = t;
      lowIdx = i;
    }
    if (t >= smoothTempC && t <= highT) {
      highT = t;
      highIdx = i;
    }
  }

  outCount = count;
  if (count >= 2 && (maxT - minT) >= 4.0f) {
    if (lowIdx < 0) {
      outBx = cfg.tempTable[highIdx].bx;
      outBy = cfg.tempTable[highIdx].by;
      outBz = cfg.tempTable[highIdx].bz;
    } else if (highIdx < 0) {
      outBx = cfg.tempTable[lowIdx].bx;
      outBy = cfg.tempTable[lowIdx].by;
      outBz = cfg.tempTable[lowIdx].bz;
    } else if (lowIdx == highIdx || fabsf(cfg.tempTable[highIdx].tempC - cfg.tempTable[lowIdx].tempC) < 0.1f) {
      outBx = cfg.tempTable[lowIdx].bx;
      outBy = cfg.tempTable[lowIdx].by;
      outBz = cfg.tempTable[lowIdx].bz;
    } else {
      float frac = (smoothTempC - cfg.tempTable[lowIdx].tempC) /
                   (cfg.tempTable[highIdx].tempC - cfg.tempTable[lowIdx].tempC);
      if (frac < 0.0f) frac = 0.0f;
      if (frac > 1.0f) frac = 1.0f;
      outBx = cfg.tempTable[lowIdx].bx + frac * (cfg.tempTable[highIdx].bx - cfg.tempTable[lowIdx].bx);
      outBy = cfg.tempTable[lowIdx].by + frac * (cfg.tempTable[highIdx].by - cfg.tempTable[lowIdx].by);
      outBz = cfg.tempTable[lowIdx].bz + frac * (cfg.tempTable[highIdx].bz - cfg.tempTable[lowIdx].bz);
    }
    return true;
  }

  outBx = cfg.gyroBiasX;
  outBy = cfg.gyroBiasY;
  outBz = cfg.gyroBiasZ;
  return false;
}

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
  double tareSumAx = 0.0, tareSumAy = 0.0, tareSumAz = 0.0;
  int tareCount = 0;
  unsigned long tareStartMs = 0;

  bool estimatorInitialized = false;
  bool smoothTempInit = false;
  float smoothTempC = 25.0f;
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

    float effBx = localCfg.gyroBiasX;
    float effBy = localCfg.gyroBiasY;
    float effBz = localCfg.gyroBiasZ;
    int tempTableCount = 0;
    bool tempCompActive = evalTempTable(localCfg, smoothTempC, effBx, effBy, effBz, tempTableCount);

    ImuRawData raw = imu.readScaled(effBx, effBy, effBz);
    if (raw.valid) {
      if (!smoothTempInit) {
        smoothTempC = raw.tempC;
        smoothTempInit = true;
      } else {
        smoothTempC += 0.01f * (raw.tempC - smoothTempC);
      }
    }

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
        float bx = 0, by = 0, bz = 0, calTempC = smoothTempC;
        if (imu.calibrateGyroBias(bx, by, bz, 1500, &calTempC)) {
          int bin = tempToBin(calTempC);
          if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            gConfig.gyroBiasX = bx;
            gConfig.gyroBiasY = by;
            gConfig.gyroBiasZ = bz;
            if (gConfig.tempTable[bin].valid) {
              gConfig.tempTable[bin].tempC = 0.5f * gConfig.tempTable[bin].tempC + 0.5f * calTempC;
              gConfig.tempTable[bin].bx    = 0.5f * gConfig.tempTable[bin].bx    + 0.5f * bx;
              gConfig.tempTable[bin].by    = 0.5f * gConfig.tempTable[bin].by    + 0.5f * by;
              gConfig.tempTable[bin].bz    = 0.5f * gConfig.tempTable[bin].bz    + 0.5f * bz;
            } else {
              gConfig.tempTable[bin].valid = true;
              gConfig.tempTable[bin].tempC = calTempC;
              gConfig.tempTable[bin].bx    = bx;
              gConfig.tempTable[bin].by    = by;
              gConfig.tempTable[bin].bz    = bz;
            }
            localCfg = gConfig;
            gConfigDirty = true;
            xSemaphoreGive(gMutex);
          }
          smoothTempC = calTempC;
          tempCompActive = evalTempTable(localCfg, smoothTempC, effBx, effBy, effBz, tempTableCount);
          estimator.reset();
          estimatorInitialized = false;
          prevMicros = micros();
          gCalNotifyCode = 2;
          Serial.printf("[CAL] Bias guardado (%.1f°C, cajón %d): X=%.2f Y=%.2f Z=%.2f\n", calTempC, bin, bx, by, bz);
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

    // Guardar lectura cruda sin rotar para poder calcular la alineación 3D en Tarar 0°
    ImuRawData rawUnaligned = raw;

    // Aplicar rotación 3D de montaje: R_y(mountPitch) * R_x(-mountRoll)
    // Corrige inclinación física (pitch y roll) del sensor debajo del asiento antes de Modelo 1 y Modelo 2
    if (sensorHealthy && (fabsf(localCfg.mountRollDeg) > 0.01f || fabsf(localCfg.mountPitchDeg) > 0.01f)) {
      const float deg2rad = 0.0174532925f;
      float rRad = localCfg.mountRollDeg * deg2rad;
      float pRad = localCfg.mountPitchDeg * deg2rad;
      float cr = cosf(rRad), sr = sinf(rRad);
      float cp = cosf(pRad), sp = sinf(pRad);

      auto rotVec = [&](float x, float y, float z, float& ox, float& oy, float& oz) {
        float y1 = cr * y - sr * z;
        float z1 = sr * y + cr * z;
        ox =  cp * x + sp * z1;
        oy =  y1;
        oz = -sp * x + cp * z1;
      };

      rotVec(rawUnaligned.ax, rawUnaligned.ay, rawUnaligned.az, raw.ax, raw.ay, raw.az);
      rotVec(rawUnaligned.gx, rawUnaligned.gy, rawUnaligned.gz, raw.gx, raw.gy, raw.gz);
    }

    if (sensorHealthy) {
      if (!estimatorInitialized) {
        estimator.initFromAccel(raw.ay, raw.az);
        estimatorInitialized = true;
      }
      if (bootStableCount < 30) bootStableCount++;

      bool speedValid = (gLastSpeedMs > 0) && ((millis() - gLastSpeedMs) < 3000);
      estAngle = estimator.update(raw, localCfg, dt, isTurning, rawAngle, gPhoneSpeedKmh, speedValid);

      if (gRequestTareZero) {
        gRequestTareZero = false;
        if (!isStationary) {
          tareActive = false;
          gCalNotifyCode = -1;
          Serial.println("[CAL] Tare rechazado: la moto está en movimiento.");
        } else {
          tareActive = true;
          tareSumAx = 0.0;
          tareSumAy = 0.0;
          tareSumAz = 0.0;
          tareCount = 0;
          tareStartMs = millis();
          Serial.println("[CAL] Promediando alineación 3D (pitch + roll) durante 3 segundos...");
        }
      }

      if (tareActive) {
        if (!isStationary) {
          tareActive = false;
          gCalNotifyCode = -1;
          Serial.println("[CAL] Tare cancelado: la moto se movió.");
        } else {
          tareSumAx += rawUnaligned.ax;
          tareSumAy += rawUnaligned.ay;
          tareSumAz += rawUnaligned.az;
          tareCount++;
          if ((millis() - tareStartMs) >= 3000 && tareCount > 0) {
            float ax0 = (float)(tareSumAx / tareCount);
            float ay0 = (float)(tareSumAy / tareCount);
            float az0 = (float)(tareSumAz / tareCount);
            float normG = sqrtf(ax0 * ax0 + ay0 * ay0 + az0 * az0);
            if (normG > 0.5f && normG < 1.5f) {
              const float rad2deg = 57.2957795f;
              float rollDeg  = atan2f(ay0, az0) * rad2deg;
              float pitchDeg = atan2f(-ax0, sqrtf(ay0 * ay0 + az0 * az0)) * rad2deg;
              if (rollDeg > 45.0f) rollDeg = 45.0f;
              else if (rollDeg < -45.0f) rollDeg = -45.0f;
              if (pitchDeg > 45.0f) pitchDeg = 45.0f;
              else if (pitchDeg < -45.0f) pitchDeg = -45.0f;

              if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                gConfig.mountRollDeg  = rollDeg;
                gConfig.mountPitchDeg = pitchDeg;
                gConfig.calOffset     = 0.0f;
                localCfg = gConfig;
                gConfigDirty = true;
                xSemaphoreGive(gMutex);
              }
              estimator.reset();
              estimator.initFromAccel(0.0f, 1.0f);
              estAngle = 0.0f;
              tareActive = false;
              gCalNotifyCode = 1;
              Serial.printf("[CAL] Alineación 3D OK (%d muestras): Roll=%.2f°, Pitch=%.2f° (a0=%.2f, %.2f, %.2f g)\n",
                            tareCount, rollDeg, pitchDeg, ax0, ay0, az0);
            } else {
              tareActive = false;
              gCalNotifyCode = -1;
              Serial.printf("[CAL] Tare rechazado: ||g|| fuera de rango (%.2f g)\n", normG);
            }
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
        relays.update(estAngle, localCfg, gPhoneSpeedKmh, speedValid, luxL, luxR);
      } else {
        relays.forceOff(luxL, luxR);
      }
    } else {
      relays.forceOff(luxL, luxR);
    }

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
      gTelemetry.angleDeg       = estAngle;
      gTelemetry.ax             = raw.ax;
      gTelemetry.ay             = raw.ay;
      gTelemetry.az             = raw.az;
      gTelemetry.wxDegS         = raw.gx;
      gTelemetry.wyDegS         = raw.gy;
      gTelemetry.wzDegS         = raw.gz;
      gTelemetry.effBiasX       = effBx;
      gTelemetry.effBiasY       = effBy;
      gTelemetry.effBiasZ       = effBz;
      gTelemetry.totalG         = totalG;
      gTelemetry.tempC          = smoothTempC;
      gTelemetry.lightLeftOn    = luxL;
      gTelemetry.lightRightOn   = luxR;
      gTelemetry.isTurning      = isTurning;
      gTelemetry.isStationary   = isStationary;
      gTelemetry.tempCompActive = tempCompActive;
      gTelemetry.fallCutoff     = fallCutoff;
      gTelemetry.tempTableCount = tempTableCount;
      bool gpsOkNow = (gLastSpeedMs > 0) && ((millis() - gLastSpeedMs) < 3000);
      gTelemetry.gpsActive      = gpsOkNow;
      gTelemetry.gpsKmh         = gpsOkNow ? gPhoneSpeedKmh : 0.0f;
      gTelemetry.mpuOk          = sensorHealthy;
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
