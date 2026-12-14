#include "mpu6050_driver.h"
#include <Wire.h>
#include <math.h>

bool Mpu6050Driver::writeRegister(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool Mpu6050Driver::begin(int sdaPin, int sclPin) {
  Wire.begin(sdaPin, sclPin);
  Wire.setClock(400000); // I2C Fast Mode 400 kHz
  delay(50);

  // Despertar MPU6050 (PWR_MGMT_1 = 0x6B)
  if (!writeRegister(0x6B, 0x00)) return false;
  delay(10);

  // DLPF_CFG = 5 -> Ancho de banda ~10 Hz (recorta vibración de motor antes del filtro)
  writeRegister(0x1A, 0x05);

  // Giroscopio ±500 °/s (GYRO_CONFIG = 0x1B -> 0x08, escala 65.5 LSB/(°/s))
  writeRegister(0x1B, 0x08);

  // Acelerómetro ±8g (ACCEL_CONFIG = 0x1C -> 0x10, escala 4096 LSB/g)
  writeRegister(0x1C, 0x10);

  return true;
}

ImuRawData Mpu6050Driver::readScaled(float biasX, float biasY, float biasZ) {
  ImuRawData data = {0, 0, 1, 0, 0, 0, 25.0f, false};

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return data;

  uint8_t count = Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t)true);
  if (count < 14) return data;

  int16_t rawAx   = (Wire.read() << 8) | Wire.read();
  int16_t rawAy   = (Wire.read() << 8) | Wire.read();
  int16_t rawAz   = (Wire.read() << 8) | Wire.read();
  int16_t rawTemp = (Wire.read() << 8) | Wire.read();
  int16_t rawGx   = (Wire.read() << 8) | Wire.read();
  int16_t rawGy   = (Wire.read() << 8) | Wire.read();
  int16_t rawGz   = (Wire.read() << 8) | Wire.read();

  data.ax = rawAx / 4096.0f;
  data.ay = rawAy / 4096.0f;
  data.az = rawAz / 4096.0f;

  data.tempC = (rawTemp / 340.0f) + 36.53f;

  data.gx = (rawGx / 65.5f) - biasX;
  data.gy = (rawGy / 65.5f) - biasY;
  data.gz = (rawGz / 65.5f) - biasZ;
  data.valid = true;

  return data;
}

bool Mpu6050Driver::calibrateGyroBias(float& outBiasX, float& outBiasY, float& outBiasZ, int samples, float* outTempC) {
  double sumX = 0, sumY = 0, sumZ = 0, sumT = 0;
  int validCount = 0;

  for (int i = 0; i < samples; i++) {
    ImuRawData d = readScaled(0, 0, 0);
    if (d.valid) {
      // Abortar si la moto se mueve durante la calibración
      if (fabsf(d.gx) > 8.0f || fabsf(d.gy) > 8.0f || fabsf(d.gz) > 8.0f) {
        return false;
      }
      sumX += d.gx;
      sumY += d.gy;
      sumZ += d.gz;
      sumT += d.tempC;
      validCount++;
    }
    vTaskDelay(pdMS_TO_TICKS(4));
  }

  if (validCount < samples / 2) return false;

  outBiasX = (float)(sumX / validCount);
  outBiasY = (float)(sumY / validCount);
  outBiasZ = (float)(sumZ / validCount);
  if (outTempC) *outTempC = (float)(sumT / validCount);
  return true;
}
