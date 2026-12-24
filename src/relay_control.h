#ifndef RELAY_CONTROL_H
#define RELAY_CONTROL_H

#include "config.h"

class RelayControl {
public:
  void begin();
  void bootFlash(uint8_t flashes = 2, unsigned long onMs = 80, unsigned long offMs = 80);
  void forceOff(bool& outLeftOn, bool& outRightOn);
  void update(float angleDeg, const SystemConfig& cfg, float currentSpeedKmh, bool speedValid, bool& outLeftOn, bool& outRightOn);

private:
  bool leftState = false;
  bool rightState = false;
  unsigned long lastLeftSwitchMs = 0;
  unsigned long lastRightSwitchMs = 0;
  void writePin(int pin, bool turnOn);
};

#endif
