#include "lean_estimator.h"
#include <math.h>

static constexpr float RAD2DEG = 57.2957795f;

void LeanEstimator::reset() {
  phi1 = 0.0f;
  xPhi = 0.0f;
  xBias = 0.0f;
  P00 = 1.0f; P01 = 0.0f;
  P10 = 0.0f; P11 = 0.5f;
  gzFast = 0.0f;
  gyLpf1 = 0.0f; gyF = 0.0f;
  gzLpf1 = 0.0f; gzF = 0.0f;
}

void LeanEstimator::ekfUpdate(float zMeas, float R, bool gateInnov) {
  if (!isfinite(zMeas) || !isfinite(R) || R <= 1e-5f) return;

  float S = P00 + R;
  if (!isfinite(S) || S <= 1e-6f) return;

  float yInnov = zMeas - xPhi;

  // Rechazo de innovaciones (outliers por baches o frenadas bruscas)
  if (gateInnov && (yInnov * yInnov > 25.0f * S)) {
    return;
  }

  float K0 = P00 / S;
  float K1 = P10 / S;

  xPhi  += K0 * yInnov;
  xBias += K1 * yInnov;

  float P00_t = P00;
  float P01_t = P01;
  P00 -= K0 * P00_t;
  P01 -= K0 * P01_t;
  P10 -= K1 * P00_t;
  P11 -= K1 * P01_t;
}

float LeanEstimator::update(const ImuRawData& imu, const SystemConfig& cfg, float dt, bool& outIsTurning, float& outRawAngle) {
  if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;

  // Guardia NaN/Inf
  if (!isfinite(xPhi) || !isfinite(phi1) || !isfinite(P00)) {
    reset();
  }

  // Usar hypotf(ay, az) para que la frenada (ax) no invalide la compuerta de roll
  float aYZ = hypotf(imu.ay, imu.az);
  float phiAccDeg = atan2f(imu.ay, imu.az) * RAD2DEG;

  // LPF ~5 Hz sobre gz para detección rápida de guiñada
  float alphaFast = dt / ((1.0f / (2.0f * 3.14159f * 5.0f)) + dt);
  gzFast += alphaFast * (imu.gz - gzFast);

  // LPF ~0.7 Hz en 2 etapas sobre gy y gz antes del cociente cinemático
  float alphaSlow = dt / ((1.0f / (2.0f * 3.14159f * 0.7f)) + dt);
  gyLpf1 += alphaSlow * (imu.gy - gyLpf1);
  gyF    += alphaSlow * (gyLpf1 - gyF);

  gzLpf1 += alphaSlow * (imu.gz - gzLpf1);
  gzF    += alphaSlow * (gzLpf1 - gzF);

  // ---------------------------------------------------
  // MODELO 1: Filtro Complementario Adaptativo (mejorado con hypot(ay,az))
  // ---------------------------------------------------
  bool turning1 = (fabsf(aYZ - 1.0f) > cfg.accThresh) || (fabsf(gzFast) > cfg.m1Yaw);
  float alphaEff = turning1 ? 1.0f : cfg.alpha;
  phi1 = alphaEff * (phi1 + imu.gx * dt) + (1.0f - alphaEff) * phiAccDeg;

  // ---------------------------------------------------
  // MODELO 2: EKF + Compuerta Continua + Cinemática 3D Filtrada
  // ---------------------------------------------------
  float rate = imu.gx - xBias;
  xPhi += rate * dt;

  const float qBias = 0.00005f;
  P00 += dt * (dt * P11 - P01 - P10 + cfg.qAngle);
  P01 -= dt * P11;
  P10 -= dt * P11;
  P11 += qBias * dt;

  // 1) Actualización continua del acelerómetro (se apaga suavemente cuando hay guiñada o fuerza centrífuga)
  float yw = fabsf(gzFast);
  float Racc = cfg.rStraight
             + powf(4.0f * yw, 2.0f) * (1.0f + 100.0f * powf(yw, 4.0f))
             + powf(30.0f * (aYZ - 1.0f), 2.0f);
  ekfUpdate(phiAccDeg, Racc, false);

  // 2) Actualización cinemática en curva con gyF/gzF filtrados y varianza R ∝ 1/ω²
  float w = hypotf(gyF, gzF);
  bool turning2 = (w >= cfg.m2Yaw);
  if (w >= 0.8f && fabsf(gzF) >= 0.3f) {
    float signGz = (gzF >= 0.0f) ? 1.0f : -1.0f;
    float phiKin = atan2f(gyF * signGz, fabsf(gzF)) * RAD2DEG;
    float Rk = powf(RAD2DEG * 1.0f / fmaxf(w, 0.5f), 2.0f) + powf(0.32f * imu.gx, 2.0f);
    ekfUpdate(phiKin, Rk, true);
  }

  outIsTurning = (cfg.model == 1) ? turning1 : turning2;
  outRawAngle  = (cfg.model == 1) ? phi1 : xPhi;

  float finalAngle = outRawAngle - cfg.calOffset;
  if (cfg.invertAxis) finalAngle = -finalAngle;

  if (!isfinite(finalAngle)) finalAngle = 0.0f;
  return finalAngle;
}
