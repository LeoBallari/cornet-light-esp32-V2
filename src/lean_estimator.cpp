#include "lean_estimator.h"
#include <math.h>

static constexpr float RAD2DEG = 57.2957795f;
static constexpr float XBIAS_MAX_DPS = 2.5f;

void LeanEstimator::reset() {
  phi1 = 0.0f;
  xPhi = 0.0f;
  xBias = 0.0f;
  P00 = 1.0f; P01 = 0.0f;
  P10 = 0.0f; P11 = 0.5f;
  gzFast = 0.0f;
  gyLpf1 = 0.0f; gyF = 0.0f;
  gzLpf1 = 0.0f; gzF = 0.0f;
  rejectedKinCount = 0;
}

void LeanEstimator::initFromAccel(float ay, float az) {
  float phi0 = atan2f(ay, az) * RAD2DEG;
  if (!isfinite(phi0)) phi0 = 0.0f;
  phi1 = phi0;
  xPhi = phi0;
}

void LeanEstimator::ekfUpdate(float zMeas, float R, bool gateInnov, bool updateBias) {
  if (!isfinite(zMeas) || !isfinite(R) || R <= 1e-5f) return;

  float S = P00 + R;
  if (!isfinite(S) || S <= 1e-6f) return;

  float yInnov = zMeas - xPhi;

  // Rechazo de innovaciones (outliers por baches o frenadas bruscas)
  if (gateInnov && (yInnov * yInnov > 25.0f * S)) {
    rejectedKinCount++;
    if (rejectedKinCount > 150) {
      P00 = 1.0f;
      rejectedKinCount = 0;
    }
    return;
  }
  if (gateInnov) rejectedKinCount = 0;

  float K0 = P00 / S;
  float K1 = updateBias ? (P10 / S) : 0.0f;

  xPhi += K0 * yInnov;
  if (updateBias) {
    xBias += K1 * yInnov;
    if (xBias > XBIAS_MAX_DPS) xBias = XBIAS_MAX_DPS;
    else if (xBias < -XBIAS_MAX_DPS) xBias = -XBIAS_MAX_DPS;
  }

  float P00_t = P00;
  float P01_t = P01;
  P00 -= K0 * P00_t;
  if (updateBias) {
    P01 -= K0 * P01_t;
    P10 -= K1 * P00_t;
    P11 -= K1 * P01_t;
    float pSym = 0.5f * (P01 + P10);
    P01 = pSym;
    P10 = pSym;
  } else {
    // Forma simétrica cuando la medición solo corrige ángulo (no bias)
    P01 = (1.0f - K0) * P01_t;
    P10 = P01;
  }

  // Saneamiento numérico: acotar varianzas
  if (!isfinite(P00) || P00 < 1e-4f) P00 = 1e-4f;
  else if (P00 > 25.0f) P00 = 25.0f;
  if (!isfinite(P11) || P11 < 1e-6f) P11 = 1e-6f;
  else if (P11 > 2.0f) P11 = 2.0f;
}

float LeanEstimator::update(const ImuRawData& imu, const SystemConfig& cfg, float dt, bool& outIsTurning, float& outRawAngle, float speedKmh, bool speedValid) {
  if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;

  // Guardia NaN/Inf
  if (!isfinite(xPhi) || !isfinite(phi1) || !isfinite(P00)) {
    reset();
  }

  float aYZ = hypotf(imu.ay, imu.az);
  float totalG = sqrtf(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az);
  float phiAccDeg = atan2f(imu.ay, imu.az) * RAD2DEG;
  float longAccExcess = fmaxf(0.0f, fabsf(imu.ax) - 0.25f);

  // LPF ~5 Hz sobre gz para detección rápida de guiñada
  float alphaFast = dt / ((1.0f / (2.0f * 3.14159f * 5.0f)) + dt);
  gzFast += alphaFast * (imu.gz - gzFast);

  // LPF ~2.0 Hz (1 etapa) sobre gy y gz para respuesta ágil en chicanas
  float alphaKin = dt / ((1.0f / (2.0f * 3.14159f * 2.0f)) + dt);
  gyF += alphaKin * (imu.gy - gyF);
  gzF += alphaKin * (imu.gz - gzF);

  // ---------------------------------------------------
  // MODELO 1: Filtro Complementario Adaptativo + bloqueo por aceleración longitudinal
  // ---------------------------------------------------
  bool turning1 = (fabsf(gzFast) > cfg.m1Yaw);
  bool isTransientRoll = (fabsf(imu.gx) > 35.0f);
  bool holdAcc1 = (fabsf(aYZ - 1.0f) > cfg.accThresh)
               || (fabsf(totalG - 1.0f) > cfg.accThresh)
               || (fabsf(imu.ax) > 0.25f)
               || isTransientRoll;
  float alphaEff = (turning1 || holdAcc1) ? 1.0f : cfg.alpha;
  phi1 = alphaEff * (phi1 + imu.gx * dt) + (1.0f - alphaEff) * phiAccDeg;

  // ---------------------------------------------------
  // MODELO 2: EKF + Compuerta Continua (incluye |ax|) + Cinemática 3D (con rTurn)
  // ---------------------------------------------------
  float rate = imu.gx - xBias;
  xPhi += rate * dt;

  const float qBias = 0.00005f;
  P00 += dt * (dt * P11 - P01 - P10 + cfg.qAngle);
  P01 -= dt * P11;
  P10 -= dt * P11;
  P11 += qBias * dt;

  // 1) Actualización continua del acelerómetro:
  //    - Rampa progresiva en guiñada baja (0-3 °/s) para frenar rebote al enderezar
  //    - Solo actualiza xBias en recta estable para no contaminar el bias en curva
  if (!isTransientRoll) {
    float yw = fabsf(gzFast);
    float Racc = cfg.rStraight
               + powf(2.0f * yw, 2.0f) + 25.0f * powf(yw, 4.0f)
               + powf(30.0f * (aYZ - 1.0f), 2.0f)
               + powf(25.0f * longAccExcess, 2.0f);
    bool canUpdateBias = (yw < 2.0f)
                      && (fabsf(aYZ - 1.0f) < 0.12f)
                      && (fabsf(imu.ax) < 0.15f);
    ekfUpdate(phiAccDeg, Racc, false, canUpdateBias);
  }

  // 2) Actualización cinemática en curva:
  //    - Piso elevado (w >= 4.0 °/s, |gzF| >= 2.0 °/s) para evitar saltos/inversión al salir de esquina
  //    - No modifica xBias (solo corrige ángulo)
  float w = hypotf(gyF, gzF);
  bool turning2 = (w >= cfg.m2Yaw);
  if (w >= 4.0f && fabsf(gzF) >= 2.0f) {
    float signGz = (gzF >= 0.0f) ? 1.0f : -1.0f;
    float phiKin = atan2f(gyF * signGz, fabsf(gzF)) * RAD2DEG;
    float rTurnScale = fmaxf(0.01f, cfg.rTurn) / 0.08f;
    float Rk = (powf(RAD2DEG * 1.0f / fmaxf(w, 0.5f), 2.0f) + powf(0.32f * imu.gx, 2.0f)) * rTurnScale;
    ekfUpdate(phiKin, Rk, true, false);
  }

  // 3) Actualización complementaria opcional por velocidad GPS (curvas sostenidas >= 20 km/h):
  //    - Más selectiva para evitar efecto del retardo GPS en esquinas urbanas
  //    - No modifica xBias (solo corrige ángulo)
  if (speedValid && speedKmh >= 20.0f && fabsf(gzF) >= 3.0f && fabsf(imu.ax) < 0.25f) {
    float vMs = speedKmh / 3.6f;
    float wzRad = gzF / RAD2DEG;
    float phiSpeed = atan2f(vMs * wzRad, 9.80665f) * RAD2DEG;
    float Rv = 20.0f * (1.0f + 4.0f * fabsf(imu.ax));
    ekfUpdate(phiSpeed, Rv, true, false);
  }

  outIsTurning = (cfg.model == 1) ? turning1 : turning2;
  outRawAngle  = (cfg.model == 1) ? phi1 : xPhi;

  float finalAngle = outRawAngle - cfg.calOffset;
  if (cfg.invertAxis) finalAngle = -finalAngle;

  if (!isfinite(finalAngle)) finalAngle = 0.0f;
  return finalAngle;
}
