#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <DHT.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>

// --- Network & ThingsBoard Credentials ---
const char* ssid = "Hivin";
const char* password = "hivin123";
const char* mqtt_server = "mqtt.eu.thingsboard.cloud";
const char* token = "9diy5ixJU1P3P3MiUEbW"; // Get this from your Device page

WiFiClient espClient;
PubSubClient client(espClient);

// --- Pin Definitions ---
const int ds18b20Pin = 4;
const int dhtPin = 5;
const int rxPin = 16; 
const int txPin = 17; 
const uint32_t GPSBaud = 9600;

TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

OneWire oneWire(ds18b20Pin);
DallasTemperature ds18b20(&oneWire);
DHT dht(dhtPin, DHT22);

// --- Task 2: Variance-Based Weights ---
const float W_DHT = 0.744;
const float W_DS18 = 0.256;

// --- Timing Control ---
unsigned long previousMillis = 0;
const long interval = 2000; 

// --- 1D Kalman Filter Implementation ---
class SimpleKalmanFilter {
  private:
    float R_measure, P_estimate, Q_process, X_state, K_gain;     

  public:
    SimpleKalmanFilter(float r, float p, float q, float initial_state) {
      R_measure = r; P_estimate = p; Q_process = q; X_state = initial_state;
    }
    float updateEstimate(float measurement) {
      P_estimate = P_estimate + Q_process;
      K_gain = P_estimate / (P_estimate + R_measure);
      X_state = X_state + K_gain * (measurement - X_state);
      P_estimate = (1.0 - K_gain) * P_estimate;
      return X_state;
    }
};

SimpleKalmanFilter kf(0.0089, 1.0, 0.01, 31.5);

void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Connecting to ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWiFi connected");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
}

void reconnect() {
  // Loop until we're reconnected
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");
    // Connect using the ThingsBoard Token as the MQTT username
    if (client.connect("ESP32_Node_1", token, NULL)) {
      Serial.println("connected to ThingsBoard");
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 5 seconds");
      delay(5000);
    }
  }
}

void setup() {
  Serial.begin(115200);
  gpsSerial.begin(GPSBaud, SERIAL_8N1, rxPin, txPin);
  
  ds18b20.begin();
  dht.begin();
  
  setup_wifi();
  client.setServer(mqtt_server, 1883);
}

void loop() {
  // 1. Maintain WiFi and MQTT connection
  if (!client.connected()) {
    reconnect();
  }
  client.loop(); // Keeps the MQTT connection alive

  // 2. Constantly feed the GPS parser
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }

  // 3. Execute sensor reading and transmission every 2 seconds
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= interval) {
    previousMillis = currentMillis;

    float tempDHT = dht.readTemperature();
    ds18b20.requestTemperatures(); 
    float tempDS18 = ds18b20.getTempCByIndex(0);

    if (!isnan(tempDHT) && tempDS18 != DEVICE_DISCONNECTED_C) {
      
      float observationZ = (W_DHT * tempDHT) + (W_DS18 * tempDS18);
      float kalmanTemp = kf.updateEstimate(observationZ);

      double lat = 0.0;
      double lng = 0.0;
      
      if (gps.location.isValid()) {
        lat = gps.location.lat();
        lng = gps.location.lng();
      }

      // --- 4. Format and Transmit JSON to ThingsBoard ---
      // Allocate memory for the JSON document
      StaticJsonDocument<256> doc;
      
      // Populate the JSON object
      doc["temp_dht"] = tempDHT;
      doc["temp_ds18"] = tempDS18;
      doc["temp_fused"] = kalmanTemp;
      doc["lat"] = lat;
      doc["lng"] = lng;
      doc["node_id"] = "Node_1";

      // Serialize it into a character array
      char jsonBuffer[256];
      serializeJson(doc, jsonBuffer);

      // Publish to ThingsBoard's required telemetry topic
      client.publish("v1/devices/me/telemetry", jsonBuffer);
      
      Serial.print("Published: ");
      Serial.println(jsonBuffer);
      
    } else {
      Serial.println("Error: Sensor read failed.");
    }
  }
}