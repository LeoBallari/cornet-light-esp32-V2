#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// ==========================================
// 1. PINOUT HARDWARE (ESP32 + MPU6050 + 2 RELÉS)
// ==========================================
#define PIN_I2C_SDA       21
#define PIN_I2C_SCL       22

#define PIN_RELAY_LEFT    18
#define PIN_RELAY_RIGHT   19

// La mayoría de los módulos relé con optoacoplador se activan con LOW.
#define RELAY_ACTIVE_LOW  true

// Tiempo mínimo (ms) entre conmutaciones de relé para evitar rebote
#define RELAY_MIN_DWELL_MS 250

// ==========================================
// 2. CONFIGURACIÓN BLUETOOTH LOW ENERGY (BLE)
// ==========================================
#define BLE_DEVICE_NAME   "CornetLight"
#define BLE_SERVICE_UUID  "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define BLE_CHAR_TEL_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define BLE_CHAR_CMD_UUID "1c95d5e3-d8f7-413a-bf3d-7a2e5d7be87e"
#define BLE_CHAR_CFG_UUID "2c84a1b0-36e1-4688-b7f5-ea07361b26a9"

// ==========================================
// 3. TABLA TÉRMICA DE BIAS DEL GIROSCOPIO
// ==========================================
static constexpr int   TEMP_BIN_COUNT = 13;   // 5 °C a 65 °C en pasos de 5 °C
static constexpr float TEMP_BIN_MIN   = 5.0f;
static constexpr float TEMP_BIN_STEP  = 5.0f;

struct TempBiasEntry {
  bool  valid = false;
  float tempC = 0.0f;
  float bx    = 0.0f;
  float by    = 0.0f;
  float bz    = 0.0f;
};

// ==========================================
// 4. ESTRUCTURAS COMPARTIDAS (CORE 0 <-> CORE 1)
// ==========================================
struct SystemConfig {
  uint8_t model = 2;            // 1 = Complementario Adaptativo, 2 = EKF 3D (Recomendado)

  // Parámetros Modelo 1
  float alpha = 0.985f;
  float accThresh = 0.08f;      // g (sobre hypot(ay, az))
  float m1Yaw = 2.0f;           // °/s

  // Parámetros Modelo 2 (EKF Propuesta Validada)
  float qAngle = 0.004f;
  float rStraight = 0.08f;      // r0 base del acelerómetro en recta
  float rTurn = 0.10f;          // factor escala cinemática
  float m2Yaw = 2.0f;           // °/s

  // Calibración y Orientación
  float calOffset = 0.0f;       // Offset residual de montaje (°)
  float mountRollDeg = 0.0f;    // Alineación 3D física en roll (°)
  float mountPitchDeg = 0.0f;   // Alineación 3D física en pitch (°)
  float gyroBiasX = 0.0f;       // Bias calibrado eje X (°/s)
  float gyroBiasY = 0.0f;
  float gyroBiasZ = 0.0f;
  bool invertAxis = false;

  // Tabla térmica de bias (cajones cada 5 °C)
  TempBiasEntry tempTable[TEMP_BIN_COUNT];

  // Luces Auxiliares y Protección de Caballete
  float lightThresh = 10.0f;    // Umbral de encendido (°)
  float lightHyst = 2.0f;       // Histéresis de apagado (°)
  float minSpeedKmh = 0.0f;     // 0 = desactivado (para banco)
  bool manualBothLights = false;
};

struct TelemetryData {
  float angleDeg = 0.0f;
  float ax = 0.0f;
  float ay = 0.0f;
  float az = 1.0f;
  float wxDegS = 0.0f;
  float wyDegS = 0.0f;
  float wzDegS = 0.0f;
  float effBiasX = 0.0f;
  float effBiasY = 0.0f;
  float effBiasZ = 0.0f;
  float totalG = 1.0f;
  float tempC = 25.0f;
  bool lightLeftOn = false;
  bool lightRightOn = false;
  bool isTurning = false;
  bool isStationary = false;
  bool tempCompActive = false;
  bool fallCutoff = false;
  int  tempTableCount = 0;
  bool gpsActive = false;
  float gpsKmh = 0.0f;
  bool mpuOk = false;
};

extern SystemConfig gConfig;
extern TelemetryData gTelemetry;
extern SemaphoreHandle_t gMutex;

// Velocidad opcional enviada desde el GPS del móvil (km/h)
extern volatile float gPhoneSpeedKmh;
extern volatile unsigned long gLastSpeedMs;

// Banderas atómicas entre Core 0 y Core 1
extern volatile bool gRequestTareZero;
extern volatile bool gRequestGyroCal;
extern volatile bool gClearTempTable;
extern volatile bool gConfigDirty;     // Core 0 guarda en NVS cuando está en true
extern volatile int  gCalNotifyCode;   // 0=none, 1=tareOK, 2=gyroOK, -1=rejectedMoving, 3=tableCleared

// Control remoto opcional de luces ("cmd":"lights")
extern volatile bool gRemoteLightsActive;
extern volatile bool gRemoteLeft;
extern volatile bool gRemoteRight;
extern volatile unsigned long gLastRemoteLightsMs;

#endif
