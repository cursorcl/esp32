# esp32

Conjunto de pruebas con el controlador ESP32.

## Objetivo del proyecto

Este proyecto reúne experimentos con la placa **ESP32 (WT32-ETH01)** orientados a la
**detección y seguimiento de balizas BLE en formato iBeacon**. El ESP32 escanea de forma
continua los dispositivos Bluetooth Low Energy cercanos, identifica los que anuncian datos
iBeacon de Apple (`0x4C 0x00` + `0x02 0x15`), extrae su información de identificación y
estima la distancia al emisor a partir de la potencia de señal recibida (RSSI).

El objetivo final es servir de base para soluciones IoT de **posicionamiento y presencia por
proximidad** (por ejemplo, detectar etiquetas iBeacon y reportar sus lecturas a una plataforma
central mediante MQTT).

### Datos que se extraen de cada iBeacon

- **UUID** (16 bytes)
- **Major** y **Minor** (2 bytes cada uno)
- **Tx Power** (potencia de transmisión calibrada)
- **RSSI** (potencia de señal recibida)
- **Distancia estimada** (calculada a partir de RSSI y Tx Power)

## Sketches incluidos

### `ble_iBeacon/`

Escáner BLE básico. Detecta iBeacons, decodifica sus campos (UUID, Major, Minor, Tx Power) y
calcula la distancia aproximada, imprimiendo los resultados por el **monitor serie** a 115200
baudios. No requiere conectividad de red.

### `ble_iBeacon_wifi_mqtt/`

Versión completa orientada a IoT. Además de detectar y decodificar los iBeacons:

- Se conecta a una red **WiFi**.
- Sincroniza la hora mediante **NTP** (configurado para Chile, UTC-4).
- Publica cada detección como un mensaje **JSON** en un broker **MQTT**, en el topic
  `esp32_1/valor`.

El JSON publicado incluye: `uuid`, `major`, `minor`, `txpower`, `rssi`, `distance`, `ip` y
`time`.

## Configuración

El sketch `ble_iBeacon_wifi_mqtt` requiere ajustar al inicio del archivo las credenciales y
parámetros del entorno:

- `ssid` / `password`: red WiFi.
- `mqtt_server` / `mqtt_port`: dirección y puerto del broker MQTT.
- `gmtOffset_sec` / `daylightOffset_sec`: zona horaria para la sincronización NTP.

## Requisitos

- Placa ESP32 (probado con **WT32-ETH01**).
- Arduino IDE con soporte para ESP32.
- Librerías: `BLEDevice` (incluida en el core de ESP32), `WiFi` y `PubSubClient` (solo para el
  sketch con MQTT).
