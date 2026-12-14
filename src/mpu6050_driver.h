#ifndef MPU6050_DRIVER_H
#define MPU6050_DRIVER_H

#include <Arduino.h>

struct ImuRawData {
  float ax;    // g
  float ay;    // g
  float az;    // g
  float gx;    // °/s (Roll rate)
  float gy;    // °/s (Pitch rate)
  float gz;    // °/s (Yaw rate)
  float tempC; // °C del chip MPU6050
  bool valid;
};

class Mpu6050Driver {
public:
  bool begin(int sdaPin, int sclPin);
  ImuRawData readScaled(float biasX, float biasY, float biasZ);
  bool calibrateGyroBias(float& outBiasX, float& outBiasY, float& outBiasZ, int samples = 250, float* outTempC = nullptr);

private:
  static constexpr uint8_t MPU_ADDR = 0x68;
  bool writeRegister(uint8_t reg, uint8_t val);
};

#endif
