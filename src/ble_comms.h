#ifndef BLE_COMMS_H
#define BLE_COMMS_H

#include "config.h"

class BleComms {
public:
  void begin();
  void loop();
  void loadConfigFromNVS(SystemConfig& cfg);
  void saveConfigToNVS(const SystemConfig& cfg);

  static void handleCommandPayload(const char* payload, size_t length);

private:
  unsigned long lastTelemetryMs = 0;
  unsigned long lastSerialMonMs = 0;

  void sendTelemetry();
};

#endif
