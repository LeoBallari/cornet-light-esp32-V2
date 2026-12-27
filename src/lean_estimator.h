#ifndef LEAN_ESTIMATOR_H
#define LEAN_ESTIMATOR_H

#include "config.h"
#include "mpu6050_driver.h"

class LeanEstimator {
public:
  void reset();
  void initFromAccel(float ay, float az);
  float update(const ImuRawData& imu, const SystemConfig& cfg, float dt,
               bool& outIsTurning, float& outRawAngle,
               float speedKmh = 0.0f, bool speedValid = false);

private:
  // Estado Modelo 1
  float phi1 = 0.0f;

  // Estado Modelo 2 (EKF 2 estados: ángulo y bias residual)
  float xPhi = 0.0f;
  float xBias = 0.0f;
  float P00 = 1.0f, P01 = 0.0f, P10 = 0.0f, P11 = 0.5f;

  // Filtros pasa-bajos para guiñada y cabeceo/guiñada cinemática
  float gzFast = 0.0f;             // LPF ~5 Hz
  float gyLpf1 = 0.0f, gyF = 0.0f; // LPF ~2.0 Hz
  float gzLpf1 = 0.0f, gzF = 0.0f; // LPF ~2.0 Hz

  int rejectedKinCount = 0;
  void ekfUpdate(float zMeas, float R, bool gateInnov, bool updateBias);
};

#endif
