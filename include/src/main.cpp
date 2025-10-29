#include <Arduino.h>
#include <WiFi.h>                 // ESP32 Wi-Fi stack
#include <BlynkSimpleEsp32.h>     // Blynk client for ESP32
#include <DHTesp.h>               // DHT22 helper
#include <Wire.h>                 // I2C master (used by BH1750)
#include <BH1750.h>               // Light sensor
#include "secrets.h"              // <-- ใส่ความลับของคุณ (ไม่ขึ้น Git)

// ===== Pins =====
#define PIN_DHT_SENSOR           4
#define PIN_MIST_RELAY          27  // Active-Low -> LOW = ON
#define PIN_FAN_RELAY           14  // Active-Low -> LOW = ON
#define PIN_CURTAIN_OPEN_RELAY  26
#define PIN_CURTAIN_CLOSE_RELAY 25
#define PIN_WATER_RELAY         12  // Active-Low
#define PIN_SOIL_ANALOG         34  // ADC input

// ===== I2C Pins for BH1750 =====
#define I2C_SDA_PIN             21
#define I2C_SCL_PIN             22

// ===== Virtual Pins (Blynk) =====
#define VPIN_TEMP_SET        V1
#define VPIN_HUMIDITY_SET    V2
#define VPIN_TEMPERATURE     V41
#define VPIN_HUMIDITY        V42
#define VPIN_MANUAL_MIST     V20
#define VPIN_MANUAL_FAN      V21
#define VPIN_STATUS          V30
#define VPIN_AUTO_MODE       V31
#define VPIN_LUX             V40
#define VPIN_MANUAL_OPEN     V10
#define VPIN_MANUAL_CLOSE    V11
#define VPIN_MANUAL_WATER    V22
#define VPIN_SOIL_PERCENT    V43
#define VPIN_LUX_SETPOINT    V0

// ===== Devices =====
DHTesp dhtSensor;
BH1750 bh1750LightSensor;

// ===== Measurements =====
float airTemperatureCelsius = 0.0f;
float airRelativeHumidity   = 0.0f;
float ambientLightLux       = 0.0f;

// ===== Base settings =====
float targetTemperatureCelsius = 28.0f;
float targetHumidityPercent     = 60.0f;
float temperatureHysteresis     = 1.0f;
float humidityHysteresis        = 5.0f;

// ===== Mist thresholds =====
const float mistTurnOnTemperatureCelsius  = 30.0f;
const float mistTurnOffTemperatureCelsius = 25.0f;

// ===== Light thresholds =====
const float luxGaugeMaxCap = 50000.0f;
float targetLuxSetpoint    = 20000.0f;
float luxDeadband          = 5000.0f;

// ===== Soil moisture thresholds & calibration =====
int   soilAdcDryValue      = 3200;  // dry reference (calibrate on site)
int   soilAdcWetValue      = 1200;  // wet reference (calibrate on site)
const float waterOnBelowSoilPercent = 60.0f;

float soilMoisturePercent  = 0.0f;

// ===== States =====
bool autoModeEnabled = true;
bool mistRelayState  = false;
bool fanRelayState   = false;
bool waterRelayState = false;

// ===== Curtain state =====
enum CurtainState { CURTAIN_STOPPED, CURTAIN_OPENING, CURTAIN_CLOSING };
CurtainState curtainState = CURTAIN_STOPPED;
unsigned long curtainStopAtMillis = 0;
const unsigned long curtainMoveDurationMillis = 20000; // 20s

// ===== Timers =====
unsigned long lastSensorReadMillis = 0;
const unsigned long sensorReadIntervalMillis = 3000;

// ===== Helpers =====
void setMistRelay(bool turnOn) {
  mistRelayState = turnOn;
  digitalWrite(PIN_MIST_RELAY, turnOn ? LOW : HIGH); // Active-low
  Blynk.virtualWrite(VPIN_MANUAL_MIST, turnOn ? 1 : 0);
  Serial.println(String("Mist: ") + (turnOn ? "ON" : "OFF"));
}

void setFanRelay(bool turnOn) {
  fanRelayState = turnOn;
  digitalWrite(PIN_FAN_RELAY, turnOn ? LOW : HIGH); // Active-low
  Blynk.virtualWrite(VPIN_MANUAL_FAN, turnOn ? 1 : 0);
  Serial.println(String("Fan: ") + (turnOn ? "ON" : "OFF"));
}

void setWaterRelay(bool turnOn) {
  waterRelayState = turnOn;
  digitalWrite(PIN_WATER_RELAY, turnOn ? LOW : HIGH); // Active-low
  Blynk.virtualWrite(VPIN_MANUAL_WATER, turnOn ? 1 : 0);
  Serial.println(String("Water: ") + (turnOn ? "ON" : "OFF"));
}

// ===== Curtain control =====
void startCurtainOpening() {
  digitalWrite(PIN_CURTAIN_CLOSE_RELAY, HIGH);
  digitalWrite(PIN_CURTAIN_OPEN_RELAY, LOW);
  curtainState = CURTAIN_OPENING;
  curtainStopAtMillis = millis() + curtainMoveDurationMillis;
  Serial.println("Curtain: OPENING for 20s");
}

void startCurtainClosing() {
  digitalWrite(PIN_CURTAIN_OPEN_RELAY, HIGH);
  digitalWrite(PIN_CURTAIN_CLOSE_RELAY, LOW);
  curtainState = CURTAIN_CLOSING;
  curtainStopAtMillis = millis() + curtainMoveDurationMillis;
  Serial.println("Curtain: CLOSING for 20s");
}

void stopCurtainMotion() {
  digitalWrite(PIN_CURTAIN_OPEN_RELAY, HIGH);
  digitalWrite(PIN_CURTAIN_CLOSE_RELAY, HIGH);
  curtainState = CURTAIN_STOPPED;
  Serial.println("Curtain: STOP");
}

void checkCurtainAutoStop() {
  if (curtainState != CURTAIN_STOPPED && millis() >= curtainStopAtMillis) {
    stopCurtainMotion();
    Blynk.virtualWrite(VPIN_MANUAL_OPEN, 0);
    Blynk.virtualWrite(VPIN_MANUAL_CLOSE, 0);
  }
}

// ===== Sensors =====
float computeSoilPercentFromAdc(int adcValue) {
  // map: dry -> 0%, wet -> 100%
  float percent = (float)(soilAdcDryValue - adcValue) * 100.0f /
                  (float)(soilAdcDryValue - soilAdcWetValue);
  if (percent < 0)   percent = 0;
  if (percent > 100) percent = 100;
  return percent;
}

void readAllSensors() {
  // DHT22
  TempAndHumidity dhtData = dhtSensor.getTempAndHumidity();
  if (dhtSensor.getStatus() == 0) {
    airTemperatureCelsius = dhtData.temperature;
    airRelativeHumidity   = dhtData.humidity;
    Serial.printf("✅ DHT22 - Temp: %.1f°C | Hum: %.1f%%\n",
                  airTemperatureCelsius, airRelativeHumidity);
  } else {
    Serial.println("❌ DHT Error: " + String(dhtSensor.getStatusString()));
    airTemperatureCelsius = 0;
    airRelativeHumidity   = 0;
  }

  // BH1750
  if (bh1750LightSensor.measurementReady()) {
    float measuredLux = bh1750LightSensor.readLightLevel();
    if (!isnan(measuredLux) && measuredLux >= 0) {
      if (measuredLux > luxGaugeMaxCap) measuredLux = luxGaugeMaxCap;
      ambientLightLux = measuredLux;
      Serial.printf("✅ BH1750 - Lux: %.1f lx\n", ambientLightLux);
    } else {
      Serial.println("❌ BH1750 Error: Invalid reading");
      ambientLightLux = 0;
    }
  } else {
    Serial.println("⚠️ BH1750 not ready (keep last)");
  }

  // Soil moisture (HD-38 analog)
  int soilAdcReading = analogRead(PIN_SOIL_ANALOG);
  soilMoisturePercent = computeSoilPercentFromAdc(soilAdcReading);
  Serial.printf("🌱 Soil moisture: %.1f%% (ADC=%d; dry=%d, wet=%d)\n",
                soilMoisturePercent, soilAdcReading, soilAdcDryValue, soilAdcWetValue);

  Blynk.virtualWrite(VPIN_SOIL_PERCENT, soilMoisturePercent);
}

// ===== Auto Logic =====
void runAutomation() {
  if (!autoModeEnabled) return;

  // Mist by temperature
  if (airTemperatureCelsius >= mistTurnOnTemperatureCelsius)        setMistRelay(true);
  else if (airTemperatureCelsius <= mistTurnOffTemperatureCelsius)  setMistRelay(false);

  // Fan by humidity
  if (airRelativeHumidity >  targetHumidityPercent + humidityHysteresis) setFanRelay(true);
  else if (airRelativeHumidity < targetHumidityPercent - humidityHysteresis) setFanRelay(false);

  // Curtain by light
  if (curtainState == CURTAIN_STOPPED) {
    if (ambientLightLux >= targetLuxSetpoint) {
      startCurtainClosing();
    } else if (ambientLightLux <= max(0.0f, targetLuxSetpoint - luxDeadband)) {
      startCurtainOpening();
    }
  }

  // Water by soil moisture
  if (soilMoisturePercent < waterOnBelowSoilPercent) setWaterRelay(true);
  else                                               setWaterRelay(false);
}

// ===== Push to Blynk =====
void pushReadingsToBlynk() {
  Blynk.virtualWrite(VPIN_TEMPERATURE, airTemperatureCelsius);
  Blynk.virtualWrite(VPIN_HUMIDITY,    airRelativeHumidity);
  Blynk.virtualWrite(VPIN_LUX,         ambientLightLux);

  String curtainText;
  switch (curtainState) {
    case CURTAIN_OPENING: curtainText = "OPENING"; break;
    case CURTAIN_CLOSING: curtainText = "CLOSING"; break;
    default:              curtainText = "STOP";     break;
  }

  String statusLine = "🌡 " + String(airTemperatureCelsius, 1) + "°C | "
                    + "💧 " + String(airRelativeHumidity, 1) + "% | "
                    + "🌤️ " + String(ambientLightLux, 1) + " lx | "
                    + "🎯 LuxSet " + String(targetLuxSetpoint, 0) + " (±" + String(luxDeadband, 0) + ") | "
                    + "🌱 " + String(soilMoisturePercent, 1) + "% | "
                    + "Mist:"   + (mistRelayState  ? "ON" : "OFF") + " | "
                    + "Fan:"    + (fanRelayState   ? "ON" : "OFF") + " | "
                    + "Water:"  + (waterRelayState ? "ON" : "OFF") + " | "
                    + "Curtain:"+ curtainText + " | "
                    + "Auto:"   + (autoModeEnabled ? "ON" : "OFF");
  Blynk.virtualWrite(VPIN_STATUS, statusLine);
  Serial.println(statusLine);
}

// ===== Blynk Input Handlers =====
BLYNK_WRITE(VPIN_TEMP_SET) {
  targetTemperatureCelsius = param.asFloat();
  Serial.println("Set Temperature: " + String(targetTemperatureCelsius) + "°C");
}
BLYNK_WRITE(VPIN_HUMIDITY_SET)  {
  targetHumidityPercent = param.asFloat();
  Serial.println("Set Humidity: " + String(targetHumidityPercent) + "%");
}
BLYNK_WRITE(VPIN_MANUAL_MIST) { if (!autoModeEnabled) setMistRelay(param.asInt()); }
BLYNK_WRITE(VPIN_MANUAL_FAN)  { if (!autoModeEnabled) setFanRelay(param.asInt()); }
BLYNK_WRITE(VPIN_MANUAL_WATER){ if (!autoModeEnabled) setWaterRelay(param.asInt()); }

BLYNK_WRITE(VPIN_LUX_SETPOINT) {
  targetLuxSetpoint = constrain(param.asFloat(), 0.0f, (float)luxGaugeMaxCap);
  Serial.println("Lux Setpoint: " + String(targetLuxSetpoint, 0) + " lx");
}

// ===== Blynk Connected =====
BLYNK_CONNECTED() {
  Serial.println("✅ Blynk Connected - Seeding gauges");
  Blynk.virtualWrite(VPIN_TEMPERATURE,  airTemperatureCelsius);
  Blynk.virtualWrite(VPIN_HUMIDITY,     airRelativeHumidity);
  Blynk.virtualWrite(VPIN_LUX,          ambientLightLux);
  Blynk.virtualWrite(VPIN_SOIL_PERCENT, soilMoisturePercent);
  Blynk.virtualWrite(VPIN_LUX_SETPOINT, targetLuxSetpoint);
  Blynk.virtualWrite(VPIN_MANUAL_MIST,  mistRelayState ? 1 : 0);
  Blynk.virtualWrite(VPIN_MANUAL_FAN,   fanRelayState  ? 1 : 0);
  Blynk.virtualWrite(VPIN_MANUAL_WATER, waterRelayState? 1 : 0);
  Blynk.virtualWrite(VPIN_MANUAL_OPEN,  0);
  Blynk.virtualWrite(VPIN_MANUAL_CLOSE, 0);
  Blynk.syncVirtual(VPIN_TEMP_SET, VPIN_HUMIDITY_SET, VPIN_AUTO_MODE, VPIN_LUX_SETPOINT);
}

// ===== Setup =====
void setup() {
  Serial.begin(115200);
  Serial.println("🚀 Starting Smart Farm System...");

  pinMode(PIN_MIST_RELAY, OUTPUT);
  pinMode(PIN_FAN_RELAY, OUTPUT);
  pinMode(PIN_CURTAIN_OPEN_RELAY, OUTPUT);
  pinMode(PIN_CURTAIN_CLOSE_RELAY, OUTPUT);
  pinMode(PIN_WATER_RELAY, OUTPUT);

  // Active-Low -> HIGH = OFF
  digitalWrite(PIN_MIST_RELAY, HIGH);
  digitalWrite(PIN_FAN_RELAY, HIGH);
  digitalWrite(PIN_CURTAIN_OPEN_RELAY, HIGH);
  digitalWrite(PIN_CURTAIN_CLOSE_RELAY, HIGH);
  digitalWrite(PIN_WATER_RELAY, HIGH);

  dhtSensor.setup(PIN_DHT_SENSOR, DHTesp::DHT22);
  Serial.println("✅ DHT22 Initialized");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Serial.println("✅ I2C Initialized (SDA:21, SCL:22)");

  if (bh1750LightSensor.begin(BH1750::CONTINUOUS_HIGH_RES_MODE)) {
    Serial.println("✅ BH1750 Sensor Initialized");
  } else {
    Serial.println("❌ BH1750 Sensor Failed!");
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("🔗 Connecting WiFi");
  uint32_t connectStartMillis = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - connectStartMillis < 15000) {
    delay(300);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi Connected: " + WiFi.localIP().toString());
  } else {
    Serial.println("\n⚠️ WiFi not connected (will keep trying in loop)");
  }

  Blynk.config(BLYNK_AUTH_TOKEN);   // ใช้ token จาก secrets.h
  if (WiFi.status() == WL_CONNECTED) Blynk.connect(5000);

  // Seed gauges at boot
  Blynk.virtualWrite(VPIN_TEMPERATURE,  airTemperatureCelsius);
  Blynk.virtualWrite(VPIN_HUMIDITY,     airRelativeHumidity);
  Blynk.virtualWrite(VPIN_LUX,          ambientLightLux);
  Blynk.virtualWrite(VPIN_SOIL_PERCENT, soilMoisturePercent);
  Blynk.virtualWrite(VPIN_LUX_SETPOINT, targetLuxSetpoint);

  Serial.println("✅ System Initialization Complete");
}

// ===== Loop =====
void loop() {
  Blynk.run();

  unsigned long nowMillis = millis();
  if (nowMillis - lastSensorReadMillis >= sensorReadIntervalMillis) {
    lastSensorReadMillis = nowMillis;
    readAllSensors();
    runAutomation();
    pushReadingsToBlynk();
  }

  checkCurtainAutoStop();

  if (WiFi.status() != WL_CONNECTED) {
    static uint32_t lastReconnectTryMillis = 0;
    if (millis() - lastReconnectTryMillis > 5000) {
      lastReconnectTryMillis = millis();
      Serial.println("📶 Reconnecting WiFi...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
  }

  if (WiFi.status() == WL_CONNECTED && !Blynk.connected()) {
    Serial.println("🔌 Reconnecting to Blynk...");
    Blynk.connect();
  }
}
