# AGENTS.md

## Proyecto
Firmware ESP32 (Arduino/PlatformIO) para luces de inclinación de moto: el MPU6050 estima el ángulo y conmuta dos relés; configuración y telemetría van por BLE. `index.html` es el HUD web (archivo único, sin build) con modo simulador.

## Comandos
- `pio` no está en el PATH de este equipo. Usar `C:\Users\leand\.platformio\penv\Scripts\pio.exe` o la extensión PlatformIO IDE.
- Compilar: `...\pio.exe run` (verificado).
- Flashear: `...\pio.exe run -t upload`; monitor serie: `...\pio.exe device monitor` (115200 baudios).
- No hay tests, lint, formatter ni CI. `test/` solo contiene el README de plantilla de PlatformIO; verificar compilando y probando en la placa con el monitor serie.
- Librerías: NimBLE-Arduino 2.x (los callbacks reciben `NimBLEConnInfo&`; no copiar ejemplos de la API 1.x) y ArduinoJson 7 (`JsonDocument`).

## Arquitectura
- `src/main.cpp` crea dos tareas propias; `loop()` solo duerme:
  - Core 1: `TaskSensorAndLights` a 100 Hz (MPU, estimador, relés, `gTelemetry`).
  - Core 0: `TaskBleAndNvs` (`BleComms::loop()`): notifica telemetría cada 50 ms si hay cliente, guarda NVS y escribe el monitor cada 250 ms.
- `gConfig`/`gTelemetry` se comparten entre núcleos: copiar bajo `gMutex` y no retenerlo durante I/O. El Core 1 ejecuta las calibraciones pedidas por flags (`gRequestTareZero`, `gRequestGyroCal`) y responde con `gCalNotifyCode`.
- NVS se escribe solo desde Core 0 vía `gConfigDirty`; los callbacks BLE nunca deben llamar a `saveConfigToNVS`.
- `SystemConfig.model` elige el estimador en `lean_estimator.*`: 1 = complementario, 2 = EKF (por defecto y recomendado). El PDF `GuiaAjustesModelosCornetLight.pdf` es la guía de ajuste.
- Prioridad de relés: manual → remoto (válido 2 s) → compuerta por velocidad → ángulo con histéresis; dwell mínimo de 250 ms. Sin IMU válida, ambos relés se apagan.
- Al agregar un campo a `SystemConfig`, actualizar `loadConfigFromNVS`, `saveConfigToNVS` y el HUD. `manualBothLights` no se persiste actualmente.

## Protocolo BLE ↔ HUD
- Los UUIDs están en `src/config.h` y repetidos en `index.html`: cambiar ambos.
- Telemetría: notificación JSON cada 50 ms (`angle`, `wx`, `g`, `turn`, `luxL`, `luxR`, `manual`, `model`, `thresh`, `calEvent`).
- Comandos: JSON con `cmd` (`tare`, `calGyro`, `setSpeed`, `lights`, `manualLights`, `setConfig`); mantener los nombres de campo sincronizados con `BleComms::handleCommandPayload`.
- `index.html` no tiene build ni se sirve desde el firmware. Usa CDN, así que necesita internet; para Web Bluetooth, Chrome/Android y HTTPS/localhost. El modo SIMULADOR permite trabajar sin ESP32.

## Hardware
- Pines en `src/config.h`: SDA 21, SCL 22 (MPU6050 en 0x68), relé izquierdo 18, derecho 19; relés activos en LOW.
- MPU6050: I2C 400 kHz, ±8 g, ±500 °/s, DLPF 10 Hz. Ángulo = `atan2(ay, az)`; eje de inclinación = `gx`.
- Calibración con moto quieta: tare promedia 3 s; calibración de giroscopio = 1500 muestras. Si hay movimiento se rechaza (`calEvent = -1`).

## Convenciones
- Comentarios, UI y mensajes de commit en español.
- No editar `.vscode/c_cpp_properties.json` ni `.vscode/launch.json` (generados e ignorados por git).
