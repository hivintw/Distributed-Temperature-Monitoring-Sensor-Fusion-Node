# Distributed Temperature Monitoring & Sensor Fusion Node

Firmware and SCADA backend integration for an Industrial Internet of Things (IIoT) edge sensing node built on the ESP32 platform. The device samples temperature from two complementary digital sensors alongside real-time GPS coordinates, executes onboard statistical sensor fusion and 1D Kalman filtering, and publishes structured JSON telemetry to a ThingsBoard Cloud instance over MQTT for live monitoring, alarming, and spatial temperature interpolation.

---

## System Architecture & Execution Pipeline

The edge firmware operates on a non-blocking `2000 ms` sampling cycle (`millis()`) while continuously servicing network and serial buffers in the main loop:

1. **Connectivity & Session Management (`setup_wifi`, `reconnect`)**
   Establishes a station-mode Wi-Fi connection and maintains a persistent TCP/MQTT session with `mqtt.eu.thingsboard.cloud` (port `1883`). Device authentication uses the ThingsBoard device access token passed as the MQTT username. If the broker drops, the node blocks and retries every 5 seconds until reconnected, while `client.loop()` processes keep-alive packets during normal operation.

2. **Asynchronous GPS Parsing (`TinyGPS++` & `HardwareSerial`)**
   Hardware `UART2` (`GPIO 16` RX, `GPIO 17` TX at `9600` baud) reads incoming NMEA 0183 sentences from a NEO-6M GPS module on every iteration of `loop()`, feeding bytes directly into `gps.encode()` so spatial coordinates are continuously updated without stalling sensor reads.

3. **Dual-Sensor Acquisition & Validation**
   Every 2 seconds, the node triggers temperature conversions on both a **DHT22** (`GPIO 5`) and a **DS18B20** (`GPIO 4` via 1-Wire). Before processing, the firmware validates both outputs—discarding the cycle if the DHT22 returns `NaN` or if the DS18B20 returns `DEVICE_DISCONNECTED_C` (`-127.0 °C`).

4. **Two-Stage Onboard Sensor Fusion**
   * **Inverse-Variance Weighting:** Raw readings are combined into a single observation ($Z_k$) using static weights derived from empirical sensor noise characterization (`W_DHT = 0.744`, `W_DS18 = 0.256`), assigning higher confidence to the lower-variance sensor:
     $$Z_k = (0.744 \cdot T_{\text{DHT22}}) + (0.256 \cdot T_{\text{DS18B20}})$$
   * **1D Kalman Filtering:** The weighted observation is passed into `SimpleKalmanFilter` (initialized with measurement noise covariance $R = 0.0089$, process noise covariance $Q = 0.01$, initial estimate covariance $P_0 = 1.0$, and initial state $X_0 = 31.5\text{ }^\circ\text{C}$). At each step, the filter predicts state uncertainty, computes the optimal Kalman gain ($K_k$), updates the temperature estimate ($X_k$), and updates the error covariance ($P_k$) to suppress transient noise while tracking thermal drift.

5. **Telemetry Serialization & Dispatch**
   Valid readings, the fused temperature estimate, GPS coordinates (`0.0, 0.0` until a valid satellite fix is acquired), and the node identifier (`Node_1`) are serialized into a 256-byte `StaticJsonDocument` and published to `v1/devices/me/telemetry`[cite: 3, 4, 11, 12, 13, 14, 18].

---

## ThingsBoard Cloud Integration & SCADA Backend

Incoming edge telemetry is processed by a customized ThingsBoard Root Rule Chain and rendered across two operational dashboards.

### Root Rule Chain Pipeline

![ThingsBoard Root Rule Chain]<img width="1023" height="483" alt="image" src="https://github.com/user-attachments/assets/a029fe9b-1ca9-4806-bf66-75de8869d3dd" />


When a `Post telemetry` message arrives from `ESP32Node1`, the rule chain splits execution into spatial interpolation and time-series storage:
* **Target Coordinate Injection (`Get Target Coordinates`):** Fetches server-side attributes (`ss_target_lat`, `ss_target_lng`) configured via the dashboard input widget and attaches them to message metadata.
* **Spatial Interpolation (`Calculate IDW`):** Executes a TBEL transformation script that computes the squared Euclidean distance between the node's GPS coordinates and the target coordinates, applying Inverse Distance Weighting ($w = 1 / d^2$) to calculate `idw_temp_estimate` before passing the enriched payload to `Save Timeseries`.
* **Threshold Alarming (`Check High Temp`):** Evaluates saved time-series data against thermal limits and triggers critical overheating alarms when thresholds are exceeded[cite: 18, 20, 21, 22, 24, 26].

### Live Telemetry & Dashboard Interfaces

![Device Latest Telemetry]<img width="1087" height="788" alt="image" src="https://github.com/user-attachments/assets/2e601b7d-46e6-411d-b38e-5e983df73223" />


* **Node Monitoring & Alarming Dashboard:** Displays current temperature readouts, a real-time time-series comparison contrasting raw sensor fluctuations against the stabilized `temp_fused` curve, an active alarm table (e.g., critical overheating events), and a live OpenStreetMap widget tracking `ESP32Node1` via its transmitted GPS coordinates.

  ![Live Monitoring Dashboard]<img width="1024" height="458" alt="image" src="https://github.com/user-attachments/assets/bb95fb23-957e-444b-8cc5-b4783ea93078" />


* **Spatial Temperature Estimation Dashboard:** Provides interactive server-attribute inputs (`target_lat`, `target_lng`) alongside dedicated gauges and map views to resolve and visualize localized temperature estimates (`idw_temp_estimate`) at arbitrary unmonitored coordinates in real time[cite: 19, 20, 24, 25, 27].

  ![Spatial Estimation Dashboard]<img width="1024" height="472" alt="image" src="https://github.com/user-attachments/assets/5d7bc243-2cdf-44cb-8f22-4586b68cd08a" />


---

## Hardware & Pin Mapping

| Component | Role | Interface / Protocol | ESP32 GPIO | Configuration |
| :--- | :--- | :--- | :--- | :--- |
| **ESP32** | Edge MCU & Fusion Processor | Wi-Fi (802.11 b/g/n) | Internal | Dual-core Xtensa LX6 @ 240 MHz |
| **DS18B20** | Point-source temperature probe | 1-Wire Digital Bus | `GPIO 4` | Requires 4.7 kΩ pull-up resistor on data line |
| **DHT22** | Ambient air temperature sensor | Single-Bus Digital | `GPIO 5` | Configured via `DHT(5, DHT22)` |
| **NEO-6M GPS** | Real-time geolocation | UART2 (`SERIAL_8N1`) | `GPIO 16` (RX)<br>`GPIO 17` (TX) | `9600` baud (cross-wired to module TX/RX)[cite: 3, 4] |

---

## Software Dependencies

Install the following libraries via the Arduino Library Manager or PlatformIO (`lib_deps`):

* **`WiFi`** *(ESP32 Arduino Core)* — Manages local wireless network association and IP stack initialization.
* **`PubSubClient`** *(Nick O'Leary)* — Handles MQTT client connections, keep-alive loops, and topic publishing.
* **`ArduinoJson`** *(Benoit Blanchon, v6+)* — Provides static memory allocation (`StaticJsonDocument<256>`) and deterministic JSON serialization.
* **`OneWire`** *(Paul Stoffregen)* & **`DallasTemperature`** *(Miles Burton)* — Implements 1-Wire bus signaling and temperature conversion commands for the DS18B20.
* **`DHT sensor library`** *(Adafruit)* — Interfaces with the DHT22 single-wire timing protocol.
* **`TinyGPS++`** *(Mikal Hart)* & **`HardwareSerial`** *(ESP32 Core)* — Parses NMEA strings from `UART2` into decimal degree latitude and longitude values[cite: 3, 4].

---

## Telemetry Payload & Server Keys

The edge node publishes a flat JSON payload every `2000 ms` to `v1/devices/me/telemetry`, which is subsequently enriched by the ThingsBoard Rule Chain[cite: 18, 22, 27]:

```json
{
  "temp_dht": 27.10,
  "temp_ds18": 27.50,
  "temp_fused": 27.20,
  "lat": 7.261500,
  "lng": 80.592500,
  "node_id": "Node_1"
}
