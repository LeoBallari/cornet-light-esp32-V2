#include "ble_comms.h"
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <math.h>

static Preferences prefs;
static NimBLEServer* pServer = nullptr;
static NimBLECharacteristic* pTelChar = nullptr;
static NimBLECharacteristic* pCmdChar = nullptr;
static NimBLECharacteristic* pCfgChar = nullptr;
static volatile bool gBleClientConnected = false;

static float clampFinite(float val, float minV, float maxV, float fallback) {
  if (!isfinite(val)) return fallback;
  if (val < minV) return minV;
  if (val > maxV) return maxV;
  return val;
}

static void updateCfgCharacteristic() {
  if (!pCfgChar) return;
  SystemConfig snapCfg;
  if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(15)) != pdTRUE) return;
  snapCfg = gConfig;
  xSemaphoreGive(gMutex);

  JsonDocument doc;
  doc["model"]       = snapCfg.model;
  doc["alpha"]       = roundf(snapCfg.alpha * 10000.0f) / 10000.0f;
  doc["accThresh"]   = roundf(snapCfg.accThresh * 1000.0f) / 1000.0f;
  doc["m1Yaw"]       = roundf(snapCfg.m1Yaw * 10.0f) / 10.0f;
  doc["qAngle"]      = roundf(snapCfg.qAngle * 10000.0f) / 10000.0f;
  doc["rStraight"]   = roundf(snapCfg.rStraight * 1000.0f) / 1000.0f;
  doc["rTurn"]       = roundf(snapCfg.rTurn * 1000.0f) / 1000.0f;
  doc["m2Yaw"]       = roundf(snapCfg.m2Yaw * 10.0f) / 10.0f;
  doc["invertAxis"]  = snapCfg.invertAxis;
  doc["lightThresh"] = roundf(snapCfg.lightThresh * 10.0f) / 10.0f;
  doc["lightHyst"]   = roundf(snapCfg.lightHyst * 10.0f) / 10.0f;
  doc["calOffset"]   = roundf(snapCfg.calOffset * 100.0f) / 100.0f;
  doc["mountRoll"]   = roundf(snapCfg.mountRollDeg * 100.0f) / 100.0f;
  doc["mountPitch"]  = roundf(snapCfg.mountPitchDeg * 100.0f) / 100.0f;

  JsonArray tArr = doc["tTable"].to<JsonArray>();
  for (int i = 0; i < TEMP_BIN_COUNT; i++) {
    if (!snapCfg.tempTable[i].valid) continue;
    JsonArray row = tArr.add<JsonArray>();
    row.add(roundf(snapCfg.tempTable[i].tempC * 10.0f) / 10.0f);
    row.add(roundf(snapCfg.tempTable[i].bx * 100.0f) / 100.0f);
    row.add(roundf(snapCfg.tempTable[i].by * 100.0f) / 100.0f);
    row.add(roundf(snapCfg.tempTable[i].bz * 100.0f) / 100.0f);
  }

  char buf[512];
  size_t len = serializeJson(doc, buf, sizeof(buf));
  pCfgChar->setValue((const uint8_t*)buf, len);
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) override {
    (void)server;
    (void)connInfo;
    gBleClientConnected = true;
    Serial.println("[BLE] Móvil conectado.");
  }
  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connInfo, int reason) override {
    (void)server;
    (void)connInfo;
    (void)reason;
    gBleClientConnected = false;
    Serial.println("[BLE] Móvil desconectado. Reiniciando advertising...");
    NimBLEDevice::startAdvertising();
  }
};

class CmdCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* pChar, NimBLEConnInfo& connInfo) override {
    (void)connInfo;
    std::string val = pChar->getValue();
    if (!val.empty()) {
      BleComms::handleCommandPayload(val.data(), val.size());
    }
  }
};

void BleComms::loadConfigFromNVS(SystemConfig& cfg) {
  prefs.begin("cornetlight", true);
  cfg.model       = prefs.getUChar("model", cfg.model);
  if (cfg.model != 1 && cfg.model != 2) cfg.model = 2;

  cfg.alpha       = clampFinite(prefs.getFloat("alpha", cfg.alpha), 0.50f, 0.9999f, 0.985f);
  cfg.accThresh   = clampFinite(prefs.getFloat("accTh", cfg.accThresh), 0.01f, 0.50f, 0.08f);
  cfg.m1Yaw       = clampFinite(prefs.getFloat("m1Yaw", cfg.m1Yaw), 0.5f, 30.0f, 2.0f);
  cfg.qAngle      = clampFinite(prefs.getFloat("qAng", cfg.qAngle), 0.0001f, 0.1f, 0.004f);
  cfg.rStraight   = clampFinite(prefs.getFloat("rStr", cfg.rStraight), 0.005f, 2.0f, 0.08f);
  cfg.rTurn       = clampFinite(prefs.getFloat("rTrn", cfg.rTurn), 0.005f, 2.0f, 0.10f);
  cfg.m2Yaw       = clampFinite(prefs.getFloat("m2Yaw", cfg.m2Yaw), 0.5f, 30.0f, 2.0f);
  cfg.calOffset     = clampFinite(prefs.getFloat("calOff", cfg.calOffset), -45.0f, 45.0f, 0.0f);
  cfg.mountRollDeg  = clampFinite(prefs.getFloat("mRoll", cfg.mountRollDeg), -45.0f, 45.0f, 0.0f);
  cfg.mountPitchDeg = clampFinite(prefs.getFloat("mPitch", cfg.mountPitchDeg), -45.0f, 45.0f, 0.0f);
  cfg.gyroBiasX   = clampFinite(prefs.getFloat("biasX", cfg.gyroBiasX), -25.0f, 25.0f, 0.0f);
  cfg.gyroBiasY   = clampFinite(prefs.getFloat("biasY", cfg.gyroBiasY), -25.0f, 25.0f, 0.0f);
  cfg.gyroBiasZ   = clampFinite(prefs.getFloat("biasZ", cfg.gyroBiasZ), -25.0f, 25.0f, 0.0f);
  cfg.invertAxis  = prefs.getBool("invAx", cfg.invertAxis);
  cfg.lightThresh = clampFinite(prefs.getFloat("lTh", cfg.lightThresh), 2.0f, 45.0f, 10.0f);
  cfg.lightHyst   = clampFinite(prefs.getFloat("lHyst", cfg.lightHyst), 0.5f, cfg.lightThresh - 0.5f, 2.0f);
  cfg.minSpeedKmh = clampFinite(prefs.getFloat("minSpd", cfg.minSpeedKmh), 0.0f, 60.0f, 0.0f);

  size_t readLen = prefs.getBytes("tTable", cfg.tempTable, sizeof(cfg.tempTable));
  if (readLen == sizeof(cfg.tempTable)) {
    for (int i = 0; i < TEMP_BIN_COUNT; i++) {
      if (!cfg.tempTable[i].valid ||
          !isfinite(cfg.tempTable[i].tempC) ||
          !isfinite(cfg.tempTable[i].bx) ||
          !isfinite(cfg.tempTable[i].by) ||
          !isfinite(cfg.tempTable[i].bz) ||
          cfg.tempTable[i].tempC < -20.0f || cfg.tempTable[i].tempC > 100.0f ||
          fabsf(cfg.tempTable[i].bx) > 25.0f ||
          fabsf(cfg.tempTable[i].by) > 25.0f ||
          fabsf(cfg.tempTable[i].bz) > 25.0f) {
        cfg.tempTable[i] = TempBiasEntry{};
      }
    }
  } else {
    for (int i = 0; i < TEMP_BIN_COUNT; i++) {
      cfg.tempTable[i] = TempBiasEntry{};
    }
  }
  prefs.end();
}

// SOLO se llama desde Core 0 para evitar condiciones de carrera en flash NVS
void BleComms::saveConfigToNVS(const SystemConfig& cfg) {
  prefs.begin("cornetlight", false);
  prefs.putUChar("model", cfg.model);
  prefs.putFloat("alpha", cfg.alpha);
  prefs.putFloat("accTh", cfg.accThresh);
  prefs.putFloat("m1Yaw", cfg.m1Yaw);
  prefs.putFloat("qAng", cfg.qAngle);
  prefs.putFloat("rStr", cfg.rStraight);
  prefs.putFloat("rTrn", cfg.rTurn);
  prefs.putFloat("m2Yaw", cfg.m2Yaw);
  prefs.putFloat("calOff", cfg.calOffset);
  prefs.putFloat("mRoll", cfg.mountRollDeg);
  prefs.putFloat("mPitch", cfg.mountPitchDeg);
  prefs.putFloat("biasX", cfg.gyroBiasX);
  prefs.putFloat("biasY", cfg.gyroBiasY);
  prefs.putFloat("biasZ", cfg.gyroBiasZ);
  prefs.putBool("invAx", cfg.invertAxis);
  prefs.putFloat("lTh", cfg.lightThresh);
  prefs.putFloat("lHyst", cfg.lightHyst);
  prefs.putFloat("minSpd", cfg.minSpeedKmh);
  prefs.putBytes("tTable", cfg.tempTable, sizeof(cfg.tempTable));
  prefs.end();
}

void BleComms::handleCommandPayload(const char* payload, size_t length) {
  JsonDocument doc;
  if (deserializeJson(doc, payload, length)) return;

  const char* cmd = doc["cmd"] | "";

  if (strcmp(cmd, "tare") == 0) {
    gRequestTareZero = true;
  } else if (strcmp(cmd, "calGyro") == 0) {
    gRequestGyroCal = true;
  } else if (strcmp(cmd, "clearTempTable") == 0) {
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
      for (int i = 0; i < TEMP_BIN_COUNT; i++) {
        gConfig.tempTable[i] = TempBiasEntry{};
      }
      gConfigDirty = true;
      xSemaphoreGive(gMutex);
      gCalNotifyCode = 3;
      Serial.println("[CAL] Tabla térmica de bias borrada.");
    }
  } else if (strcmp(cmd, "setSpeed") == 0) {
    float kmh = doc["kmh"] | 0.0f;
    if (isfinite(kmh) && kmh >= 0.0f && kmh < 350.0f) {
      gPhoneSpeedKmh = kmh;
      gLastSpeedMs = millis();
    }
  } else if (strcmp(cmd, "lights") == 0) {
    if (!doc["auto"].isNull() && doc["auto"].as<bool>()) {
      gRemoteLightsActive = false;
    } else {
      gRemoteLeft  = (doc["l"] | 0) != 0;
      gRemoteRight = (doc["r"] | 0) != 0;
      gLastRemoteLightsMs = millis();
      gRemoteLightsActive = true;
    }
  } else if (strcmp(cmd, "manualLights") == 0) {
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      gConfig.manualBothLights = doc["value"] | false;
      xSemaphoreGive(gMutex);
    }
  } else if (strcmp(cmd, "setConfig") == 0) {
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
      if (!doc["model"].isNull()) {
        uint8_t m = doc["model"];
        if (m == 1 || m == 2) gConfig.model = m;
      }
      if (!doc["alpha"].isNull())       gConfig.alpha       = clampFinite(doc["alpha"], 0.50f, 0.9999f, gConfig.alpha);
      if (!doc["accThresh"].isNull())   gConfig.accThresh   = clampFinite(doc["accThresh"], 0.01f, 0.50f, gConfig.accThresh);
      if (!doc["m1Yaw"].isNull())       gConfig.m1Yaw       = clampFinite(doc["m1Yaw"], 0.5f, 30.0f, gConfig.m1Yaw);
      if (!doc["qAngle"].isNull())      gConfig.qAngle      = clampFinite(doc["qAngle"], 0.0001f, 0.1f, gConfig.qAngle);
      if (!doc["rStraight"].isNull())   gConfig.rStraight   = clampFinite(doc["rStraight"], 0.005f, 2.0f, gConfig.rStraight);
      if (!doc["rTurn"].isNull())       gConfig.rTurn       = clampFinite(doc["rTurn"], 0.005f, 2.0f, gConfig.rTurn);
      if (!doc["m2Yaw"].isNull())       gConfig.m2Yaw       = clampFinite(doc["m2Yaw"], 0.5f, 30.0f, gConfig.m2Yaw);
      if (!doc["invertAxis"].isNull())  gConfig.invertAxis  = doc["invertAxis"].as<bool>();
      if (!doc["lightThresh"].isNull()) gConfig.lightThresh = clampFinite(doc["lightThresh"], 2.0f, 45.0f, gConfig.lightThresh);
      if (!doc["lightHyst"].isNull())   gConfig.lightHyst   = clampFinite(doc["lightHyst"], 0.5f, gConfig.lightThresh - 0.5f, gConfig.lightHyst);
      if (!doc["minSpeedKmh"].isNull()) gConfig.minSpeedKmh = clampFinite(doc["minSpeedKmh"], 0.0f, 60.0f, gConfig.minSpeedKmh);
      gConfigDirty = true;
      xSemaphoreGive(gMutex);
    }
  }
}

void BleComms::begin() {
  NimBLEDevice::init(BLE_DEVICE_NAME);
  NimBLEDevice::setMTU(512);

  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  NimBLEService* pService = pServer->createService(BLE_SERVICE_UUID);

  pTelChar = pService->createCharacteristic(
    BLE_CHAR_TEL_UUID,
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
  );

  pCmdChar = pService->createCharacteristic(
    BLE_CHAR_CMD_UUID,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  pCmdChar->setCallbacks(new CmdCallbacks());

  pCfgChar = pService->createCharacteristic(
    BLE_CHAR_CFG_UUID,
    NIMBLE_PROPERTY::READ
  );
  updateCfgCharacteristic();

  pService->start();
  pServer->start();

  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  pAdv->addServiceUUID(BLE_SERVICE_UUID);
  pAdv->setName(BLE_DEVICE_NAME);
  pAdv->enableScanResponse(true);
  pAdv->start();

  Serial.printf("[BLE] Esperando conexión como '%s'...\n", BLE_DEVICE_NAME);
}

void BleComms::sendTelemetry() {
  TelemetryData snapTel;
  SystemConfig snapCfg;

  if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    snapTel = gTelemetry;
    snapCfg = gConfig;
    xSemaphoreGive(gMutex);
  } else {
    return;
  }

  JsonDocument doc;
  doc["angle"]  = roundf(snapTel.angleDeg * 10.0f) / 10.0f;
  doc["ax"]     = roundf(snapTel.ax * 100.0f) / 100.0f;
  doc["ay"]     = roundf(snapTel.ay * 100.0f) / 100.0f;
  doc["az"]     = roundf(snapTel.az * 100.0f) / 100.0f;
  doc["wx"]     = roundf(snapTel.wxDegS * 10.0f) / 10.0f;
  doc["wy"]     = roundf(snapTel.wyDegS * 10.0f) / 10.0f;
  doc["wz"]     = roundf(snapTel.wzDegS * 10.0f) / 10.0f;
  doc["bx"]     = roundf(snapTel.effBiasX * 100.0f) / 100.0f;
  doc["by"]     = roundf(snapTel.effBiasY * 100.0f) / 100.0f;
  doc["bz"]     = roundf(snapTel.effBiasZ * 100.0f) / 100.0f;
  doc["g"]      = roundf(snapTel.totalG * 100.0f) / 100.0f;
  doc["temp"]   = roundf(snapTel.tempC * 10.0f) / 10.0f;
  doc["stat"]   = snapTel.isStationary ? 1 : 0;
  doc["tComp"]  = snapTel.tempCompActive ? 1 : 0;
  doc["tCnt"]   = snapTel.tempTableCount;
  doc["fall"]   = snapTel.fallCutoff ? 1 : 0;
  doc["turn"]   = snapTel.isTurning ? 1 : 0;
  doc["luxL"]   = snapTel.lightLeftOn ? 1 : 0;
  doc["luxR"]   = snapTel.lightRightOn ? 1 : 0;
  doc["manual"] = snapCfg.manualBothLights ? 1 : 0;
  doc["model"]  = snapCfg.model;
  doc["thresh"] = snapCfg.lightThresh;
  doc["gps"]    = snapTel.gpsActive ? 1 : 0;
  doc["spd"]    = roundf(snapTel.gpsKmh * 10.0f) / 10.0f;
  doc["mpu"]    = snapTel.mpuOk ? 1 : 0;

  int notif = gCalNotifyCode;
  if (notif != 0) {
    gCalNotifyCode = 0;
    doc["calEvent"] = notif;
  }

  char jsonBuf[384];
  size_t len = serializeJson(doc, jsonBuf, sizeof(jsonBuf));
  pTelChar->setValue((const uint8_t*)jsonBuf, len);
  pTelChar->notify();
}

void BleComms::loop() {
  unsigned long now = millis();

  // Guardar en NVS únicamente desde Core 0
  if (gConfigDirty) {
    SystemConfig snapCfg;
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
      snapCfg = gConfig;
      gConfigDirty = false;
      xSemaphoreGive(gMutex);
      saveConfigToNVS(snapCfg);
      updateCfgCharacteristic();
    }
  }

  if (gBleClientConnected && (now - lastTelemetryMs >= 50)) {
    lastTelemetryMs = now;
    sendTelemetry();
  }

  if (now - lastSerialMonMs >= 250) {
    lastSerialMonMs = now;
    TelemetryData snapTel;
    SystemConfig snapCfg;
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      snapTel = gTelemetry;
      snapCfg = gConfig;
      xSemaphoreGive(gMutex);
      if (!snapTel.mpuOk) {
        Serial.printf("[MON] MPU:ERROR I2C | Rele IZQ(%d):OFF | Rele DER(%d):OFF | BLE:%s\n",
                      PIN_RELAY_LEFT, PIN_RELAY_RIGHT, gBleClientConnected ? "OK" : "WAIT");
      } else {
        float absAng = fabsf(snapTel.angleDeg);
        const char* dir = (absAng < 0.5f) ? "CENTRO" : (snapTel.angleDeg < 0.0f ? "IZQ" : "DER");
        float onTh = snapCfg.lightThresh;
        float offTh = fmaxf(0.5f, snapCfg.lightThresh - snapCfg.lightHyst);
        const char* modo = snapCfg.manualBothLights ? "MANUAL"
                         : (gRemoteLightsActive && (now - gLastRemoteLightsMs < 2000)) ? "REMOTO"
                         : "AUTO";
        Serial.printf("[MON] Ang:%5.1f° %-6s | %-5s | T:%4.1f°C (%d/13) | IZQ(%d):%-3s DER(%d):%-3s | %s | BLE:%s\n",
                      absAng, dir,
                      snapTel.isTurning ? "CURVA" : "RECTA",
                      snapTel.tempC, snapTel.tempTableCount,
                      PIN_RELAY_LEFT,  snapTel.lightLeftOn  ? "ON" : "OFF",
                      PIN_RELAY_RIGHT, snapTel.lightRightOn ? "ON" : "OFF",
                      modo,
                      gBleClientConnected ? "OK" : "WAIT");
      }
    }
  }
}
