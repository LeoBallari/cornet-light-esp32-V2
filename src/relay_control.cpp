#include "relay_control.h"
#include <math.h>

void RelayControl::writePin(int pin, bool turnOn) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(pin, turnOn ? LOW : HIGH);
  } else {
    digitalWrite(pin, turnOn ? HIGH : LOW);
  }
}

void RelayControl::begin() {
  pinMode(PIN_RELAY_LEFT, OUTPUT);
  pinMode(PIN_RELAY_RIGHT, OUTPUT);
  leftState = false;
  rightState = false;
  writePin(PIN_RELAY_LEFT, false);
  writePin(PIN_RELAY_RIGHT, false);
}

// Doble destello de confirmación de arranque: los relés conmutan brevemente y quedan apagados.
void RelayControl::bootFlash(uint8_t flashes, unsigned long onMs, unsigned long offMs) {
  for (uint8_t i = 0; i < flashes; i++) {
    writePin(PIN_RELAY_LEFT, true);
    writePin(PIN_RELAY_RIGHT, true);
    leftState = true;
    rightState = true;
    vTaskDelay(pdMS_TO_TICKS(onMs));
    writePin(PIN_RELAY_LEFT, false);
    writePin(PIN_RELAY_RIGHT, false);
    leftState = false;
    rightState = false;
    if (i + 1 < flashes) {
      vTaskDelay(pdMS_TO_TICKS(offMs));
    }
  }
}

void RelayControl::forceOff(bool& outLeftOn, bool& outRightOn) {
  leftState = false;
  rightState = false;
  writePin(PIN_RELAY_LEFT, false);
  writePin(PIN_RELAY_RIGHT, false);
  outLeftOn = false;
  outRightOn = false;
}

void RelayControl::update(float angleDeg, const SystemConfig& cfg, float currentSpeedKmh, bool speedValid, bool& outLeftOn, bool& outRightOn) {
  // Fail-safe si hay NaN/Inf
  if (!isfinite(angleDeg)) {
    forceOff(outLeftOn, outRightOn);
    return;
  }

  unsigned long now = millis();

  bool remoteValid = gRemoteLightsActive && (now - gLastRemoteLightsMs < 2000);

  if (cfg.manualBothLights) {
    leftState = true;
    rightState = true;
  } else if (remoteValid) {
    bool wantLeft = gRemoteLeft;
    bool wantRight = gRemoteRight;
    if (wantLeft != leftState && (now - lastLeftSwitchMs >= RELAY_MIN_DWELL_MS)) {
      leftState = wantLeft;
      lastLeftSwitchMs = now;
    }
    if (wantRight != rightState && (now - lastRightSwitchMs >= RELAY_MIN_DWELL_MS)) {
      rightState = wantRight;
      lastRightSwitchMs = now;
    }
  } else if (cfg.minSpeedKmh > 0.5f && speedValid && currentSpeedKmh < cfg.minSpeedKmh) {
    // Compuerta por velocidad (evita encender luces en el caballete)
    leftState = false;
    rightState = false;
  } else {
    float onTh  = cfg.lightThresh;
    float offTh = fmaxf(0.5f, cfg.lightThresh - cfg.lightHyst);

    bool wantLeft = leftState;
    if (angleDeg <= -onTh) wantLeft = true;
    else if (angleDeg > -offTh) wantLeft = false;

    bool wantRight = rightState;
    if (angleDeg >= onTh) wantRight = true;
    else if (angleDeg < offTh) wantRight = false;

    if (wantLeft != leftState && (now - lastLeftSwitchMs >= RELAY_MIN_DWELL_MS)) {
      leftState = wantLeft;
      lastLeftSwitchMs = now;
    }
    if (wantRight != rightState && (now - lastRightSwitchMs >= RELAY_MIN_DWELL_MS)) {
      rightState = wantRight;
      lastRightSwitchMs = now;
    }
  }

  writePin(PIN_RELAY_LEFT, leftState);
  writePin(PIN_RELAY_RIGHT, rightState);

  outLeftOn = leftState;
  outRightOn = rightState;
}
