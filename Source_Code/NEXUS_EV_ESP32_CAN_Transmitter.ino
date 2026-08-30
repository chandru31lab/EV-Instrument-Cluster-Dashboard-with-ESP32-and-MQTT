/*
 * NEXUS EV DASHBOARD - ESP32 MAIN ECU
 *
 * ESP32:
 * - Sensor monitoring
 * - Encoder processing
 * - MQTT/dashboard communication
 * - Thermal protection
 * - Safety logic
 * - Sends motor commands to STM32 through CAN
 *
 * STM32:
 * - Receives CAN ID 0x200
 * - Generates PWM
 * - Controls direction
 * - Drives TB6612FNG
 *
 * CAN ID 0x200:
 * Byte 0: Direction (0=STOP, 1=FORWARD, 2=BACKWARD, 3=BRAKE)
 * Byte 1: PWM (0-255)
 * Byte 2: Frequency MSB
 * Byte 3: Frequency LSB
 */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <SPI.h>
#include <mcp_can.h>

// ================================================================
// WIFI
// ================================================================
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// ================================================================
// MQTT
// ================================================================
const char* MQTT_BROKER = "YOUR_MQTT_BROKER";
const int MQTT_PORT = 8883;
const char* MQTT_USER = "YOUR_MQTT_USERNAME";
const char* MQTT_PASS = "YOUR_MQTT_PASSWORD";

// ================================================================
// MQTT TOPICS
// ================================================================
#define TOPIC_SPEED "vehicle/speed"
#define TOPIC_RPM "vehicle/rpm"
#define TOPIC_CURRENT "vehicle/current"
#define TOPIC_VOLTAGE "vehicle/voltage"
#define TOPIC_TEMP "vehicle/temp"
#define TOPIC_FREQUENCY "vehicle/frequency"

#define TOPIC_COMMAND "vehicle/command"
#define TOPIC_PWM "vehicle/pwm"
#define TOPIC_FREQCTRL "vehicle/freqctrl"
#define TOPIC_MODE_CMD "vehicle/mode_cmd"
#define TOPIC_INDICATOR "vehicle/indicator"
#define TOPIC_LED "led/control"

// ================================================================
// ENCODER PINS
// ================================================================
#define ENCODER_A_PIN 18
#define ENCODER_B_PIN 19

// ================================================================
// SENSOR PINS
// ================================================================
#define PIN_VOLTAGE_SENSOR 34
#define PIN_CURRENT_SENSOR 35
#define PIN_DS18B20 4

// ================================================================
// MCP2515 CAN PINS
// ================================================================
#define CAN_SCK_PIN 21
#define CAN_MISO_PIN 22
#define CAN_MOSI_PIN 23
#define CAN_CS_PIN 15
#define CAN_INT_PIN 16

#define CAN_CLOCK MCP_8MHZ
#define CAN_BAUD_RATE CAN_500KBPS

// ================================================================
// INDICATORS / LED
// ================================================================
#define PIN_LED 2
#define PIN_HEADLIGHT 12
#define PIN_HAZARD 13

// ================================================================
// CAN MOTOR COMMAND
// ================================================================
#define CAN_ID_MOTOR_COMMAND 0x200
#define MOTOR_STOP 0
#define MOTOR_FORWARD 1
#define MOTOR_BACKWARD 2
#define MOTOR_BRAKE 3

#define PWM_MIN_FREQUENCY 100
#define PWM_MAX_FREQUENCY 30000

// ================================================================
// ENCODER / WHEEL
// ================================================================
const int PPR = 333;
const float WHEEL_DIAM_M = 0.07f;
const float WHEEL_CIRC_M = WHEEL_DIAM_M * 3.14159265f;

// ================================================================
// VOLTAGE SENSOR
// ================================================================
const float VDIV_RATIO = 5.0f;
const float ADC_VREF = 3.3f;
const int ADC_MAX = 4095;

// ================================================================
// CURRENT SENSOR
// ================================================================
const float ACS712_SENSITIVITY = 0.066f;
const float CURRENT_OFFSET = 2.5f;

// ================================================================
// TEMPERATURE PROTECTION
// ================================================================
const float TEMP_OVERHEAT_THRESHOLD = 60.0f;
const int TEMP_PROTECTION_PWM = 150;

// ================================================================
// OBJECTS
// ================================================================
WiFiClientSecure wifiSecure;
PubSubClient mqttClient(wifiSecure);

OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);

MCP_CAN CAN0(CAN_CS_PIN);
bool canInitialized = false;

// ================================================================
// ENCODER VARIABLES
// ================================================================
volatile long encoderCount = 0;
volatile unsigned long lastRisingA = 0;
volatile unsigned long lastRisingB = 0;
volatile unsigned long periodA_us = 0;
volatile unsigned long periodB_us = 0;
volatile bool dirFwd = true;

// ================================================================
// LIVE SENSOR VALUES
// ================================================================
float liveSpeed = 0.0f;
float liveRpm = 0.0f;
float liveFrequency = 0.0f;
float liveVoltage = 0.0f;
float liveCurrent = 0.0f;
float liveTemp = 0.0f;
bool ds18b20Found = false;
bool overheating = false;

// ================================================================
// MANUAL OVERRIDE VALUES
// ================================================================
bool useEncoderData = true;
bool useManualVoltage = false;
bool useManualCurrent = false;
bool useManualTemp = false;

float manSpeed = 0.0f;
float manRpm = 0.0f;
float manCurrent = 0.0f;
float manVoltage = 0.0f;
float manTemp = 0.0f;
float manFrequency = 0.0f;

// ================================================================
// VEHICLE COMMAND
// ================================================================
struct VehicleCommand {
  String direction = "STOP";
  int pwm = 0;
  int freq = 5000;
  String driveMode = "NORMAL";
};

VehicleCommand cmd;

// ================================================================
// INDICATORS
// ================================================================
struct Indicators {
  bool left = false;
  bool right = false;
  bool head = false;
  bool haz = false;
};

Indicators ind;
bool ledState = false;

// ================================================================
// TIMING
// ================================================================
String serialBuffer = "";
unsigned long lastPublish = 0;
unsigned long lastReconnect = 0;
unsigned long lastEncoderCalc = 0;
unsigned long lastSensorRead = 0;
long lastEncoderCount = 0;

const unsigned long PUBLISH_INTERVAL = 500;
const unsigned long RECONNECT_INTERVAL = 5000;
const unsigned long ENCODER_CALC_MS = 200;
const unsigned long SENSOR_READ_MS = 500;

// ================================================================
// FUNCTION DECLARATIONS
// ================================================================
void setupCAN();
void transmitMotorCommandCAN();
void applyMotorCommand();
void applyPwm(int value);
void applyFrequency(int frequency);
void applyModeSettings();
void applyIndicators();
void computeEncoderMetrics();
float readVoltageSensor();
float readCurrentSensor();
float readDS18B20();
void readAllSensors();
void publishSensorData();
void mqttCallback(char* topic, byte* payload, unsigned int length);
void connectWiFi();
void connectMQTT();
void parseSerialInput(String input);
void printHelp();
void printStatus();

// ================================================================
// CAN INITIALIZATION
// ================================================================
void setupCAN() {
  Serial.println("\n========================================");
  Serial.println("Initializing MCP2515 CAN Bus");
  Serial.println("========================================");

  SPI.begin(CAN_SCK_PIN, CAN_MISO_PIN, CAN_MOSI_PIN, CAN_CS_PIN);
  pinMode(CAN_INT_PIN, INPUT);

  byte result = CAN0.begin(MCP_ANY, CAN_BAUD_RATE, CAN_CLOCK);

  if (result == CAN_OK) {
    CAN0.setMode(MCP_NORMAL);
    canInitialized = true;
    Serial.println("[CAN] MCP2515 initialized successfully");
    Serial.println("[CAN] Bitrate = 500 kbps");
  } else {
    canInitialized = false;
    Serial.printf("[CAN] Initialization FAILED. Error = %d\n", result);
    Serial.println("[CAN] Check SPI wiring and MCP2515 crystal frequency");
  }
}

// ================================================================
// SEND MOTOR COMMAND TO STM32
// ================================================================
void transmitMotorCommandCAN() {
  if (!canInitialized) {
    Serial.println("[CAN] Motor command NOT sent - CAN unavailable");
    return;
  }

  byte data[8] = {0};

  if (cmd.direction == "FORWARD") {
    data[0] = MOTOR_FORWARD;
  } else if (cmd.direction == "BACKWARD" || cmd.direction == "REVERSE") {
    data[0] = MOTOR_BACKWARD;
  } else if (cmd.direction == "BRAKE") {
    data[0] = MOTOR_BRAKE;
  } else {
    data[0] = MOTOR_STOP;
  }

  data[1] = (byte)constrain(cmd.pwm, 0, 255);

  uint16_t frequency = (uint16_t)constrain(
    cmd.freq,
    PWM_MIN_FREQUENCY,
    PWM_MAX_FREQUENCY
  );

  data[2] = highByte(frequency);
  data[3] = lowByte(frequency);

  byte result = CAN0.sendMsgBuf(
    CAN_ID_MOTOR_COMMAND,
    0,
    4,
    data
  );

  if (result == CAN_OK) {
    Serial.printf(
      "[CAN MOTOR TX] DIR=%s PWM=%d FREQ=%d Hz\n",
      cmd.direction.c_str(),
      cmd.pwm,
      frequency
    );
  } else {
    Serial.printf("[CAN MOTOR TX] FAILED Error=%d\n", result);
  }
}

// ================================================================
// APPLY MOTOR COMMAND
// ================================================================
void applyMotorCommand() {
  if (overheating && cmd.pwm > TEMP_PROTECTION_PWM) {
    cmd.pwm = TEMP_PROTECTION_PWM;
  }

  transmitMotorCommandCAN();
}

// ================================================================
// APPLY PWM
// ================================================================
void applyPwm(int value) {
  cmd.pwm = constrain(value, 0, 255);
  applyMotorCommand();
  Serial.printf("[PWM] Sent to STM32 = %d\n", cmd.pwm);
}

// ================================================================
// APPLY FREQUENCY
// ================================================================
void applyFrequency(int frequency) {
  cmd.freq = constrain(
    frequency,
    PWM_MIN_FREQUENCY,
    PWM_MAX_FREQUENCY
  );

  applyMotorCommand();
  Serial.printf("[FREQUENCY] Sent to STM32 = %d Hz\n", cmd.freq);
}

// ================================================================
// DRIVE MODE CONTROL
// ================================================================
void applyModeSettings() {
  if (cmd.driveMode == "ECO") {
    cmd.pwm = min(cmd.pwm, 120);
  } else if (cmd.driveMode == "SPORT") {
    // Full PWM allowed
  } else if (cmd.driveMode == "REGEN") {
    cmd.direction = "BRAKE";
  }

  applyMotorCommand();

  Serial.printf(
    "[MODE] %s PWM=%d FREQ=%d\n",
    cmd.driveMode.c_str(),
    cmd.pwm,
    cmd.freq
  );
}

// ================================================================
// INDICATORS
// ================================================================
void applyIndicators() {
  digitalWrite(PIN_HEADLIGHT, ind.head ? HIGH : LOW);
  digitalWrite(PIN_HAZARD, ind.haz ? HIGH : LOW);
}

// ================================================================
// ENCODER ISR A
// ================================================================
void IRAM_ATTR onRisingA() {
  unsigned long now = micros();

  if (lastRisingA > 0 && now > lastRisingA) {
    periodA_us = now - lastRisingA;
  }

  lastRisingA = now;

  int bNow = digitalRead(ENCODER_B_PIN);

  if (bNow == LOW) {
    dirFwd = true;
    encoderCount++;
  } else {
    dirFwd = false;
    encoderCount--;
  }
}

// ================================================================
// ENCODER ISR B
// ================================================================
void IRAM_ATTR onRisingB() {
  unsigned long now = micros();

  if (lastRisingB > 0 && now > lastRisingB) {
    periodB_us = now - lastRisingB;
  }

  lastRisingB = now;
}

// ================================================================
// CALCULATE ENCODER METRICS
// ================================================================
void computeEncoderMetrics() {
  noInterrupts();
  long count = encoderCount;
  unsigned long pA = periodA_us;
  interrupts();

  unsigned long now = millis();
  long delta = count - lastEncoderCount;

  float dtSec = (now - lastEncoderCalc) / 1000.0f;

  lastEncoderCount = count;
  lastEncoderCalc = now;

  if (dtSec <= 0) return;

  liveFrequency = (pA > 0) ?
    (1000000.0f / pA) :
    0.0f;

  float rps = abs(delta) / (float)PPR / dtSec;

  liveRpm = rps * 60.0f;

  float mps = rps * WHEEL_CIRC_M;

  liveSpeed = mps * 3.6f;
}

// ================================================================
// VOLTAGE SENSOR
// ================================================================
float readVoltageSensor() {
  int raw = analogRead(PIN_VOLTAGE_SENSOR);

  float vAdc = (
    (float)raw / (float)ADC_MAX
  ) * ADC_VREF;

  return vAdc * VDIV_RATIO;
}

// ================================================================
// CURRENT SENSOR
// ================================================================
float readCurrentSensor() {
  long sum = 0;

  for (int i = 0; i < 10; i++) {
    sum += analogRead(PIN_CURRENT_SENSOR);
    delayMicroseconds(100);
  }

  float vAdc = (
    (float)sum / 10.0f / ADC_MAX
  ) * ADC_VREF;

  float current = (
    vAdc - CURRENT_OFFSET
  ) / ACS712_SENSITIVITY;

  return abs(current);
}

// ================================================================
// DS18B20
// ================================================================
bool ds18b20Requested = false;
unsigned long ds18b20RequestTime = 0;

const unsigned long DS18B20_CONVERSION_MS = 750;

float readDS18B20() {
  if (!ds18b20Found) return -127.0f;

  if (!ds18b20Requested) {
    ds18b20.requestTemperatures();
    ds18b20Requested = true;
    ds18b20RequestTime = millis();
    return liveTemp;
  }

  if (millis() - ds18b20RequestTime >= DS18B20_CONVERSION_MS) {
    ds18b20Requested = false;

    float temperature = ds18b20.getTempCByIndex(0);

    if (temperature == DEVICE_DISCONNECTED_C) {
      return liveTemp;
    }

    return temperature;
  }

  return liveTemp;
}

// ================================================================
// READ ALL SENSORS
// ================================================================
void readAllSensors() {
  liveVoltage = readVoltageSensor();
  liveCurrent = readCurrentSensor();

  float temp = readDS18B20();

  if (temp > -126.0f) {
    liveTemp = temp;
  }

  if (
    liveTemp >= TEMP_OVERHEAT_THRESHOLD &&
    !overheating
  ) {
    overheating = true;

    Serial.println("[THERMAL] PROTECTION ACTIVATED");

    Serial.printf(
      "[THERMAL] Temperature = %.1f C\n",
      liveTemp
    );

    Serial.printf(
      "[THERMAL] PWM limited to %d\n",
      TEMP_PROTECTION_PWM
    );

    if (cmd.pwm > TEMP_PROTECTION_PWM) {
      cmd.pwm = TEMP_PROTECTION_PWM;
      applyMotorCommand();
    }
  }

  else if (
    liveTemp < (TEMP_OVERHEAT_THRESHOLD - 5.0f) &&
    overheating
  ) {
    overheating = false;
    Serial.println("[THERMAL] Protection cleared");
  }

  if (
    overheating &&
    cmd.pwm > TEMP_PROTECTION_PWM
  ) {
    cmd.pwm = TEMP_PROTECTION_PWM;
    applyMotorCommand();
  }
}

// ================================================================
// MQTT PUBLISH
// ================================================================
void publishSensorData() {
  if (!mqttClient.connected()) return;

  float pubSpeed = useEncoderData ? liveSpeed : manSpeed;
  float pubRpm = useEncoderData ? liveRpm : manRpm;
  float pubFreq = useEncoderData ? liveFrequency : manFrequency;

  float pubCurr = useManualCurrent ? manCurrent : liveCurrent;
  float pubVolt = useManualVoltage ? manVoltage : liveVoltage;
  float pubTemp = useManualTemp ? manTemp : liveTemp;

  char buffer[20];

  dtostrf(pubSpeed, 5, 1, buffer);
  mqttClient.publish(TOPIC_SPEED, buffer);

  dtostrf(pubRpm, 6, 0, buffer);
  mqttClient.publish(TOPIC_RPM, buffer);

  dtostrf(pubCurr, 5, 1, buffer);
  mqttClient.publish(TOPIC_CURRENT, buffer);

  dtostrf(pubVolt, 5, 1, buffer);
  mqttClient.publish(TOPIC_VOLTAGE, buffer);

  dtostrf(pubTemp, 5, 1, buffer);
  mqttClient.publish(TOPIC_TEMP, buffer);

  dtostrf(pubFreq, 6, 1, buffer);
  mqttClient.publish(TOPIC_FREQUENCY, buffer);
}

// ================================================================
// MQTT CALLBACK
// ================================================================
void mqttCallback(
  char* topic,
  byte* payload,
  unsigned int length
) {
  String msg = "";

  for (unsigned int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }

  String t(topic);

  // Main motor command JSON
  if (t == TOPIC_COMMAND) {
    StaticJsonDocument<256> doc;

    if (!deserializeJson(doc, msg)) {
      if (doc.containsKey("direction")) {
        cmd.direction = doc["direction"].as<String>();
        cmd.direction.toUpperCase();
      }

      if (doc.containsKey("pwm")) {
        cmd.pwm = constrain(
          (int)doc["pwm"],
          0,
          255
        );
      }

      if (doc.containsKey("freq")) {
        cmd.freq = constrain(
          (int)doc["freq"],
          PWM_MIN_FREQUENCY,
          PWM_MAX_FREQUENCY
        );
      }

      applyMotorCommand();
    }
  }

  // PWM command
  else if (t == TOPIC_PWM) {
    int value = constrain(
      msg.toInt(),
      0,
      255
    );

    applyPwm(value);
  }

  // Frequency command
  else if (t == TOPIC_FREQCTRL) {
    int value = constrain(
      msg.toInt(),
      PWM_MIN_FREQUENCY,
      PWM_MAX_FREQUENCY
    );

    applyFrequency(value);
  }

  // Drive mode
  else if (t == TOPIC_MODE_CMD) {
    StaticJsonDocument<256> doc;

    if (!deserializeJson(doc, msg)) {
      if (doc.containsKey("mode")) {
        cmd.driveMode = doc["mode"].as<String>();
        cmd.driveMode.toUpperCase();
      }

      if (doc.containsKey("pwm")) {
        cmd.pwm = constrain(
          (int)doc["pwm"],
          0,
          255
        );
      }

      if (doc.containsKey("freq")) {
        cmd.freq = constrain(
          (int)doc["freq"],
          PWM_MIN_FREQUENCY,
          PWM_MAX_FREQUENCY
        );
      }

      applyModeSettings();
    }
  }

  // Indicators
  else if (t == TOPIC_INDICATOR) {
    StaticJsonDocument<128> doc;

    if (!deserializeJson(doc, msg)) {
      ind.left = doc["left"] | false;
      ind.right = doc["right"] | false;
      ind.head = doc["head"] | false;
      ind.haz = doc["haz"] | false;

      applyIndicators();
    }
  }

  // LED
  else if (t == TOPIC_LED) {
    ledState = (msg == "1");

    digitalWrite(
      PIN_LED,
      ledState ? HIGH : LOW
    );
  }
}

// ================================================================
// SERIAL HELP
// ================================================================
void printHelp() {
  Serial.println("\n========== NEXUS EV ESP32 ==========");
  Serial.println("fwd:150         -> Forward PWM 150");
  Serial.println("bwd:150         -> Backward PWM 150");
  Serial.println("brake           -> Brake");
  Serial.println("stop            -> Stop motor");
  Serial.println("freqctrl:5000   -> Set PWM frequency");
  Serial.println("status          -> Show system status");
  Serial.println("help            -> Show commands");
  Serial.println("====================================");
}

// ================================================================
// SERIAL STATUS
// ================================================================
void printStatus() {
  Serial.println("\n=========== NEXUS EV STATUS ===========");

  Serial.printf("Speed       : %.2f km/h\n", liveSpeed);
  Serial.printf("RPM         : %.2f\n", liveRpm);
  Serial.printf("Voltage     : %.2f V\n", liveVoltage);
  Serial.printf("Current     : %.2f A\n", liveCurrent);
  Serial.printf("Temperature : %.2f C\n", liveTemp);

  Serial.printf(
    "Direction   : %s\n",
    cmd.direction.c_str()
  );

  Serial.printf("PWM         : %d\n", cmd.pwm);
  Serial.printf("Frequency   : %d Hz\n", cmd.freq);

  Serial.printf(
    "CAN         : %s\n",
    canInitialized ? "READY" : "FAILED"
  );

  Serial.println("======================================");
}

// ================================================================
// SERIAL COMMAND PARSER
// ================================================================
void parseSerialInput(String input) {
  input.trim();

  if (input.length() == 0) return;

  String lower = input;
  lower.toLowerCase();

  if (lower == "help") {
    printHelp();
    return;
  }

  if (lower == "status") {
    printStatus();
    return;
  }

  if (lower == "brake") {
    cmd.direction = "BRAKE";
    applyMotorCommand();
    return;
  }

  if (lower == "stop") {
    cmd.direction = "STOP";
    cmd.pwm = 0;
    applyMotorCommand();
    return;
  }

  int colonPos = input.indexOf(':');

  if (colonPos == -1) {
    Serial.println("[ERROR] Unknown command");
    return;
  }

  String field = lower.substring(0, colonPos);
  String valueString = input.substring(colonPos + 1);
  float value = valueString.toFloat();

  field.trim();

  if (field == "fwd") {
    cmd.direction = "FORWARD";
    cmd.pwm = constrain((int)value, 0, 255);
    applyMotorCommand();
    return;
  }

  if (field == "bwd") {
    cmd.direction = "BACKWARD";
    cmd.pwm = constrain((int)value, 0, 255);
    applyMotorCommand();
    return;
  }

  if (field == "freqctrl") {
    applyFrequency((int)value);
    return;
  }

  if (field == "spd" || field == "speed") {
    manSpeed = max(0.0f, value);
    useEncoderData = false;
  }

  else if (field == "rpm") {
    manRpm = max(0.0f, value);
    useEncoderData = false;
  }

  else if (field == "curr" || field == "current") {
    manCurrent = max(0.0f, value);
    useManualCurrent = true;
  }

  else if (field == "volt" || field == "voltage") {
    manVoltage = max(0.0f, value);
    useManualVoltage = true;
  }

  else if (field == "temp") {
    manTemp = value;
    useManualTemp = true;
  }

  else {
    Serial.println("[ERROR] Unknown command");
  }
}

// ================================================================
// WIFI CONNECTION
// ================================================================
void connectWiFi() {
  Serial.println("[WiFi] Connecting...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int attempts = 0;

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    attempts++;

    if (attempts > 40) {
      Serial.println("\n[WiFi] Connection timeout");
      ESP.restart();
    }
  }

  Serial.println();
  Serial.println("[WiFi] Connected");
  Serial.print("[WiFi] IP: ");
  Serial.println(WiFi.localIP());
}

// ================================================================
// MQTT CONNECTION
// ================================================================
void connectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;

  Serial.println("[MQTT] Connecting...");

  String clientId = "nexus_esp32_";
  clientId += String((uint32_t)esp_random(), HEX);

  if (mqttClient.connect(
    clientId.c_str(),
    MQTT_USER,
    MQTT_PASS
  )) {
    Serial.println("[MQTT] Connected");

    mqttClient.subscribe(TOPIC_COMMAND);
    mqttClient.subscribe(TOPIC_PWM);
    mqttClient.subscribe(TOPIC_FREQCTRL);
    mqttClient.subscribe(TOPIC_MODE_CMD);
    mqttClient.subscribe(TOPIC_INDICATOR);
    mqttClient.subscribe(TOPIC_LED);

  } else {
    Serial.printf(
      "[MQTT] Failed. State=%d\n",
      mqttClient.state()
    );
  }
}

// ================================================================
// SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println("\n========================================");
  Serial.println("NEXUS EV ESP32 MAIN ECU");
  Serial.println("ESP32 -> CAN -> STM32 -> Motor Driver");
  Serial.println("========================================");

  // Encoder
  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_A_PIN),
    onRisingA,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_B_PIN),
    onRisingB,
    RISING
  );

  // ADC
  pinMode(PIN_VOLTAGE_SENSOR, INPUT);
  pinMode(PIN_CURRENT_SENSOR, INPUT);

  analogSetAttenuation(ADC_11db);

  // DS18B20
  ds18b20.begin();

  int deviceCount = ds18b20.getDeviceCount();

  if (deviceCount > 0) {
    ds18b20Found = true;

    ds18b20.setResolution(12);

    ds18b20.setWaitForConversion(false);

    Serial.printf(
      "[DS18B20] %d sensor found\n",
      deviceCount
    );
  } else {
    Serial.println("[DS18B20] Sensor not found");
  }

  // Outputs
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_HEADLIGHT, OUTPUT);
  pinMode(PIN_HAZARD, OUTPUT);

  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_HEADLIGHT, LOW);
  digitalWrite(PIN_HAZARD, LOW);

  // CAN
  setupCAN();

  // Initial motor command
  cmd.direction = "STOP";
  cmd.pwm = 0;
  cmd.freq = 5000;

  transmitMotorCommandCAN();

  // WiFi
  connectWiFi();

  wifiSecure.setInsecure();

  mqttClient.setServer(
    MQTT_BROKER,
    MQTT_PORT
  );

  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);
  mqttClient.setKeepAlive(30);

  connectMQTT();

  // Timers
  lastEncoderCalc = millis();
  lastSensorRead = millis();
  lastEncoderCount = 0;

  readAllSensors();

  printHelp();

  Serial.println("[READY] ESP32 Main ECU Started");
}

// ================================================================
// MAIN LOOP
// ================================================================
void loop() {
  unsigned long now = millis();

  // WiFi safety
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Lost connection");

    cmd.direction = "STOP";
    cmd.pwm = 0;

    applyMotorCommand();

    connectWiFi();

    return;
  }

  // MQTT reconnect
  if (!mqttClient.connected()) {
    if (now - lastReconnect >= RECONNECT_INTERVAL) {
      lastReconnect = now;
      connectMQTT();
    }
  }

  mqttClient.loop();

  // Encoder calculation
  if (
    now - lastEncoderCalc >=
    ENCODER_CALC_MS
  ) {
    computeEncoderMetrics();
  }

  // Sensor reading
  if (
    now - lastSensorRead >=
    SENSOR_READ_MS
  ) {
    lastSensorRead = now;
    readAllSensors();
  }

  // Serial input
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (serialBuffer.length() > 0) {
        parseSerialInput(serialBuffer);
        serialBuffer = "";
      }
    } else {
      serialBuffer += c;
    }
  }

  // MQTT telemetry publish
  if (
    now - lastPublish >=
    PUBLISH_INTERVAL
  ) {
    lastPublish = now;
    publishSensorData();
  }
}
