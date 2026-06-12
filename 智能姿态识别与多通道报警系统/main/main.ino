#include <M5StickCPlus2.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <ArduinoJson.h>

// =========== 基础配置 ===========
#define WIFI_SSID "Ciallo"
#define WIFI_PASSWORD "123456789"

#define ONENET_PRODUCT_ID "43m4f1eTQD"
#define ONENET_DEVICE_ID "M5StickCPlus2_Device"
#define ONENET_DEVICE_KEY "version=2018-10-31&res=products%2F43m4f1eTQD%2Fdevices%2FM5StickCPlus2_Device&et=2281440616&method=md5&sign=KMe1yX3SS5rVFlTOUGN8mA%3D%3D"
#define ONENET_MQTT_SERVER "mqtts.heclouds.com"
#define ONENET_MQTT_PORT 1883

#define BLE_DEVICE_NAME "M5_Fall_Detector"
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

#define LED_PIN 19
#define BUZZER_PIN 2

// =========== 算法参数 ===========
const float FALL_ACC_THRESHOLD = 2.5f;
const float FALL_ANGLE_THRESHOLD = 60.0f;
const unsigned long UPDATE_INTERVAL = 100;
const unsigned long ALARM_DURATION = 20000;
const unsigned long BLE_ALERT_INTERVAL = 5000;
const unsigned long ONENET_REPORT_INTERVAL = 5000;
const int BUZZER_FREQ = 2000;

// =========== 全局变量 ===========
WiFiClient espClient;
PubSubClient client(espClient);
bool wifiConnected = false;
bool mqttConnected = false;

BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool bleConnected = false;

float accX = 0.0f, accY = 0.0f, accZ = 0.0f;
float pitch = 0.0f, roll = 0.0f;
float accMagnitude = 0.0f;

bool alarmActive = false;
unsigned long alarmStartTime = 0;
unsigned long lastBleAlertTime = 0;
unsigned long lastSensorUpdate = 0;
unsigned long lastOneNETReport = 0;
String lastFallTime = "No fall recorded";  // 初始化默认值

unsigned long reportCount = 0;
bool imuInitialized = false;
bool timeSynced = false;
unsigned long deviceStartTime = 0;  // 设备启动时间

// =========== BLE回调类 ===========
class MyBLEServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    bleConnected = true;
    Serial.println("[BLE] Connected");
    pServer->getAdvertising()->stop();
  }

  void onDisconnect(BLEServer* pServer) {
    bleConnected = false;
    Serial.println("[BLE] Disconnected");
    delay(500);
    pServer->getAdvertising()->start();
  }
};

// =========== 函数声明 ===========
void initHardware();
bool initIMU();
void initWiFi();
bool initMQTT();
void initBLE();
void syncTime();
void updateSensorData();
void calculateOrientation();
bool detectFall();
void triggerAlarm();
void stopAlarm();
void handleAlarm();
void sendBLEAlert(const char* msg);
bool uploadToOneNET();
void displayStatus();
void mqttCallback(char* topic, byte* payload, unsigned int length);
void reconnectMQTT();
String getCurrentTime();
String getCurrentTimestamp();
float roundToOneDecimal(float value);

// =========== 辅助函数 ===========
float roundToOneDecimal(float value) {
  return round(value * 10.0f) / 10.0f;
}

String getCurrentTime() {
  // 如果时间已同步，返回实际时间
  if (timeSynced) {
    time_t now = time(nullptr);
    struct tm* timeinfo = localtime(&now);
    
    char timeString[20];
    strftime(timeString, sizeof(timeString), "%Y-%m-%d %H:%M:%S", timeinfo);
    return String(timeString);
  } else {
    // 返回设备运行时间
    unsigned long uptime = millis() / 1000;
    unsigned long hours = uptime / 3600;
    unsigned long minutes = (uptime % 3600) / 60;
    unsigned long seconds = uptime % 60;
    
    char timeString[20];
    snprintf(timeString, sizeof(timeString), "Uptime: %02lu:%02lu:%02lu", hours, minutes, seconds);
    return String(timeString);
  }
}

String getCurrentTimestamp() {
  // 用于上传的时间戳
  if (timeSynced) {
    time_t now = time(nullptr);
    struct tm* timeinfo = localtime(&now);
    
    char timestamp[20];
    strftime(timestamp, sizeof(timestamp), "%Y-%m-%d %H:%M:%S", timeinfo);
    return String(timestamp);
  } else {
    // 返回相对时间戳（从设备启动开始）
    unsigned long uptime = millis();
    return "DeviceTime:" + String(uptime);
  }
}

// =========== 初始化函数 ===========
void setup() {
  initHardware();
  
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n\n=================================");
  Serial.println("   Fall Detection System v2.2");
  Serial.println("=================================");

  // 记录设备启动时间
  deviceStartTime = millis();
  
  // 初始化IMU
  if (M5.Imu.begin()) {
    imuInitialized = true;
    Serial.println("[IMU] ✓ Initialized");
  } else {
    Serial.println("[IMU] ✗ Initialization failed");
  }
  
  // 初始化WiFi
  initWiFi();
  
  // 同步时间（必须在WiFi连接后）
  if (wifiConnected) {
    syncTime();
  }
  
  // 初始化BLE
  initBLE();
  
  // 初始化MQTT
  if (wifiConnected) {
    initMQTT();
  }
  
  displayStatus();
  Serial.println("\n[SYSTEM] Ready for operation");
  
  // 立即上报一次
  uploadToOneNET();
}

void initHardware() {
  auto cfg = M5.config();
  M5.begin(cfg);
  
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  
  M5.Lcd.setRotation(3);
  M5.Lcd.fillScreen(TFT_BLACK);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setTextColor(TFT_WHITE);
}

void syncTime() {
  Serial.print("[TIME] Syncing time...");
  
  // 配置时区（北京时间，东8区）
  configTime(8 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  
  // 等待时间同步（最多10秒）
  int retry = 0;
  time_t now = time(nullptr);
  
  while (now < 8 * 3600 * 2 && retry < 20) {  // 检查时间是否合理（大于1970年）
    delay(500);
    Serial.print(".");
    now = time(nullptr);
    retry++;
  }
  
  if (now > 8 * 3600 * 2) {
    timeSynced = true;
    Serial.println(" ✓ Synced");
    
    struct tm* timeinfo = localtime(&now);
    char timeString[20];
    strftime(timeString, sizeof(timeString), "%Y-%m-%d %H:%M:%S", timeinfo);
    Serial.print("[TIME] Current time: ");
    Serial.println(timeString);
  } else {
    timeSynced = false;
    Serial.println(" ✗ Failed");
    Serial.println("[TIME] Using device uptime instead");
  }
}

void initWiFi() {
  Serial.print("\n[WiFi] Connecting to ");
  Serial.print(WIFI_SSID);
  Serial.print("...");
  
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long startTime = millis();
  
  while (WiFi.status() != WL_CONNECTED && millis() - startTime < 10000) {
    delay(500);
    Serial.print(".");
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    Serial.println(" ✓ Connected");
    Serial.print("[WiFi] IP Address: ");
    Serial.println(WiFi.localIP());
  } else {
    wifiConnected = false;
    Serial.println(" ✗ Failed");
  }
}

bool initMQTT() {
  if (!wifiConnected) {
    Serial.println("[MQTT] Cannot connect: WiFi not available");
    return false;
  }
  
  client.setServer(ONENET_MQTT_SERVER, ONENET_MQTT_PORT);
  client.setBufferSize(512);
  client.setKeepAlive(60);
  
  Serial.print("[MQTT] Connecting to OneNET...");
  
  String clientId = ONENET_DEVICE_ID;
  
  if (client.connect(clientId.c_str(), ONENET_PRODUCT_ID, ONENET_DEVICE_KEY)) {
    mqttConnected = true;
    Serial.println(" ✓ Connected");
    
    String topicSet = "$sys/" + String(ONENET_PRODUCT_ID) + "/" + String(ONENET_DEVICE_ID) + "/thing/property/set";
    client.subscribe(topicSet.c_str());
    
    return true;
  } else {
    mqttConnected = false;
    Serial.print(" ✗ Failed - State: ");
    Serial.println(client.state());
    return false;
  }
}

void initBLE() {
  Serial.print("[BLE] Initializing...");
  
  BLEDevice::init(BLE_DEVICE_NAME);
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyBLEServerCallbacks());
  
  BLEService* pService = pServer->createService(SERVICE_UUID);
  
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  
  pCharacteristic->setValue("Fall Detector v2.2");
  pService->start();
  
  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();
  
  Serial.println(" ✓ Ready");
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  Serial.print("[MQTT] Received message on topic: ");
  Serial.println(topic);
}

void reconnectMQTT() {
  if (wifiConnected && !mqttConnected) {
    Serial.println("[MQTT] Attempting to reconnect...");
    if (initMQTT()) {
      Serial.println("[MQTT] Reconnection successful");
    }
  }
}

// =========== 核心功能函数 ===========
void loop() {
  M5.update();
  unsigned long currentTime = millis();
  
  // 维护MQTT连接
  if (mqttConnected) {
    client.loop();
    
    // 定时上报数据（每5秒）
    if (currentTime - lastOneNETReport >= ONENET_REPORT_INTERVAL) {
      lastOneNETReport = currentTime;
      uploadToOneNET();
    }
  } else if (currentTime % 10000 == 0) {
    reconnectMQTT();
  }
  
  // 传感器数据更新（每100ms）
  if (currentTime - lastSensorUpdate >= UPDATE_INTERVAL) {
    lastSensorUpdate = currentTime;
    updateSensorData();
    calculateOrientation();
    
    // 摔倒检测
    if (!alarmActive && imuInitialized && detectFall()) {
      triggerAlarm();
    }
    
    // 显示更新（每秒）
    if (!alarmActive && currentTime % 1000 == 0) {
      displayStatus();
    }
  }
  
  // 报警处理
  if (alarmActive) {
    handleAlarm();
    
    if (M5.BtnA.wasPressed() || M5.BtnB.wasPressed()) {
      Serial.println("[ALARM] Manual stop by button");
      stopAlarm();
    }
  }
  
  // 手动上报功能
  if (!alarmActive && M5.BtnA.wasPressed()) {
    Serial.println("[ACTION] Manual data upload");
    uploadToOneNET();
  }
  
  delay(10);
}

void updateSensorData() {
  if (imuInitialized) {
    M5.Imu.getAccelData(&accX, &accY, &accZ);
    
    if (isnan(accX) || isnan(accY) || isnan(accZ)) {
      accX = 0.0f;
      accY = 0.0f;
      accZ = 1.0f;
    }
    
    accMagnitude = sqrt(accX*accX + accY*accY + accZ*accZ);
    
    if (accMagnitude > 20.0f) accMagnitude = 20.0f;
    if (accMagnitude < 0.0f) accMagnitude = 0.0f;
    
  } else {
    float t = millis() * 0.001f;
    accX = sin(t) * 0.15f;
    accY = cos(t * 0.7f) * 0.15f;
    accZ = 1.0f + sin(t * 0.3f) * 0.1f;
    accMagnitude = sqrt(accX*accX + accY*accY + accZ*accZ);
  }
}

void calculateOrientation() {
  if (accMagnitude > 0.1f) {
    pitch = asin(-accY / accMagnitude) * 180.0f / PI;
    roll = atan2(accX, accZ) * 180.0f / PI;
    
    if (pitch > 180.0f) pitch = 180.0f;
    if (pitch < -180.0f) pitch = -180.0f;
    if (roll > 180.0f) roll = 180.0f;
    if (roll < -180.0f) roll = -180.0f;
  }
}

bool detectFall() {
  if (!imuInitialized) return false;
  
  bool accCondition = (accMagnitude > FALL_ACC_THRESHOLD);
  bool angleCondition = (abs(pitch) > FALL_ANGLE_THRESHOLD || abs(roll) > FALL_ANGLE_THRESHOLD);
  
  if (accCondition && angleCondition) {
    Serial.print("[DETECT] Fall detected! Acc=");
    Serial.print(accMagnitude, 1);
    Serial.print("g, Pitch=");
    Serial.print(pitch, 1);
    Serial.print("°, Roll=");
    Serial.print(roll, 1);
    Serial.println("°");
    return true;
  }
  return false;
}

void triggerAlarm() {
  alarmActive = true;
  alarmStartTime = millis();
  
  // 记录摔倒时间
  lastFallTime = getCurrentTimestamp();
  
  Serial.println("\n[ALARM] ===== FALL DETECTED =====");
  Serial.print("[ALARM] Time: ");
  Serial.println(lastFallTime);
  
  // 本地报警
  M5.Lcd.fillScreen(TFT_RED);
  M5.Lcd.setTextColor(TFT_WHITE);
  M5.Lcd.setCursor(10, 30);
  M5.Lcd.setTextSize(2);
  M5.Lcd.println("FALL!");
  M5.Lcd.setTextSize(1);
  M5.Lcd.setCursor(10, 70);
  M5.Lcd.printf("Acc: %.1f g", roundToOneDecimal(accMagnitude));
  M5.Lcd.setCursor(10, 90);
  M5.Lcd.printf("Pitch: %.1f°", roundToOneDecimal(pitch));
  M5.Lcd.setCursor(10, 110);
  M5.Lcd.printf("Roll: %.1f°", roundToOneDecimal(roll));
  
  if (timeSynced) {
    M5.Lcd.setCursor(10, 130);
    M5.Lcd.print("Time: ");
    M5.Lcd.println(lastFallTime.substring(11));
  } else {
    M5.Lcd.setCursor(10, 130);
    M5.Lcd.print("Uptime: ");
    unsigned long uptime = millis() / 1000;
    M5.Lcd.printf("%02lu:%02lu", uptime / 60, uptime % 60);
  }
  
  digitalWrite(LED_PIN, HIGH);
  tone(BUZZER_PIN, BUZZER_FREQ);
  
  // BLE报警
  String bleMsg = "FALL - ";
  if (timeSynced) {
    bleMsg += lastFallTime.substring(11);
  } else {
    bleMsg += "Uptime: " + String(millis() / 1000) + "s";
  }
  sendBLEAlert(bleMsg.c_str());
  
  // 云平台报警
  uploadToOneNET();
}

void handleAlarm() {
  unsigned long currentTime = millis();
  
  digitalWrite(LED_PIN, (currentTime % 200) < 100 ? HIGH : LOW);
  
  if ((currentTime % 500) < 250) {
    tone(BUZZER_PIN, BUZZER_FREQ);
  } else {
    noTone(BUZZER_PIN);
  }
  
  if (currentTime - lastBleAlertTime >= BLE_ALERT_INTERVAL) {
    lastBleAlertTime = currentTime;
    sendBLEAlert("ALARM: Active");
  }
  
  if (currentTime - alarmStartTime >= ALARM_DURATION) {
    Serial.println("[ALARM] Auto-stop after 20s");
    stopAlarm();
  }
}

void stopAlarm() {
  alarmActive = false;
  
  digitalWrite(LED_PIN, LOW);
  noTone(BUZZER_PIN);
  
  sendBLEAlert("ALARM: Stopped");
  uploadToOneNET();
  displayStatus();
  
  Serial.println("[ALARM] Stopped\n");
}

void sendBLEAlert(const char* msg) {
  if (bleConnected && pCharacteristic) {
    pCharacteristic->setValue(msg);
    pCharacteristic->notify();
  }
}

bool uploadToOneNET() {
  if (!mqttConnected) {
    reconnectMQTT();
    if (!mqttConnected) {
      return false;
    }
  }
  
  reportCount++;
  
  String topic = "$sys/" + String(ONENET_PRODUCT_ID) + "/" + String(ONENET_DEVICE_ID) + "/thing/property/post";
  
  // 构建JSON数据
  DynamicJsonDocument doc(350);
  
  doc["id"] = String(reportCount);
  doc["version"] = "1.0";
  
  JsonObject params = doc.createNestedObject("params");
  
  // 摔倒事件状态
  JsonObject fallEvent = params.createNestedObject("fall_event");
  fallEvent["value"] = alarmActive;
  
  // 摔倒事件发生时间
  JsonObject fallTime = params.createNestedObject("fall_time");
  if (alarmActive) {
    // 报警状态时，使用当前摔倒时间
    fallTime["value"] = lastFallTime;
  } else if (lastFallTime != "No fall recorded") {
    // 非报警状态，但有过摔倒记录
    fallTime["value"] = lastFallTime;
  } else {
    // 从未摔倒过
    if (timeSynced) {
      fallTime["value"] = getCurrentTimestamp();
    } else {
      fallTime["value"] = "DeviceTime:" + String(millis());
    }
  }
  
  // 传感器数据
  JsonObject acceleration = params.createNestedObject("acceleration");
  acceleration["value"] = roundToOneDecimal(accMagnitude);
  
  JsonObject pitchObj = params.createNestedObject("pitch");
  pitchObj["value"] = roundToOneDecimal(pitch);
  
  JsonObject rollObj = params.createNestedObject("roll");
  rollObj["value"] = roundToOneDecimal(roll);
  
  String payload;
  serializeJson(doc, payload);
  
  // 调试信息
  Serial.println("\n========================================");
  Serial.println("[ONENET UPLOAD]");
  Serial.print("Report #: ");
  Serial.println(reportCount);
  Serial.print("Topic: ");
  Serial.println(topic);
  Serial.print("Payload: ");
  Serial.println(payload);
  
  Serial.print("Sensor: Acc=");
  Serial.print(roundToOneDecimal(accMagnitude), 1);
  Serial.print("g, Pitch=");
  Serial.print(roundToOneDecimal(pitch), 1);
  Serial.print("°, Roll=");
  Serial.print(roundToOneDecimal(roll), 1);
  Serial.println("°");
  
  Serial.print("Alarm: ");
  Serial.println(alarmActive ? "ACTIVE" : "NORMAL");
  
  Serial.print("Fall time: ");
  Serial.println(params["fall_time"]["value"].as<String>());
  
  Serial.print("Time synced: ");
  Serial.println(timeSynced ? "YES" : "NO");
  
  // 发布消息
  bool success = client.publish(topic.c_str(), payload.c_str());
  
  if (success) {
    Serial.println("[RESULT] ✅ UPLOAD SUCCESS");
    Serial.println("========================================\n");
    return true;
  } else {
    Serial.print("[RESULT] ❌ UPLOAD FAILED - State: ");
    Serial.println(client.state());
    Serial.println("========================================\n");
    
    mqttConnected = false;
    return false;
  }
}

void displayStatus() {
  M5.Lcd.fillScreen(TFT_BLACK);
  M5.Lcd.setTextColor(TFT_WHITE);
  M5.Lcd.setCursor(10, 10);
  M5.Lcd.setTextSize(2);
  M5.Lcd.println("Fall Detector");
  
  M5.Lcd.setTextSize(1);
  
  // 状态
  M5.Lcd.setCursor(10, 40);
  M5.Lcd.print("Status: ");
  M5.Lcd.setTextColor(alarmActive ? TFT_RED : TFT_GREEN);
  M5.Lcd.println(alarmActive ? "ALARM" : "NORMAL");
  
  // 传感器数据
  M5.Lcd.setTextColor(TFT_WHITE);
  M5.Lcd.setCursor(10, 60);
  M5.Lcd.printf("Acc: %.1f g", roundToOneDecimal(accMagnitude));
  M5.Lcd.setCursor(10, 75);
  M5.Lcd.printf("Pitch: %.1f°", roundToOneDecimal(pitch));
  M5.Lcd.setCursor(10, 90);
  M5.Lcd.printf("Roll: %.1f°", roundToOneDecimal(roll));
  
  // 时间信息
  M5.Lcd.setCursor(10, 110);
  M5.Lcd.print("Time: ");
  M5.Lcd.setTextColor(timeSynced ? TFT_GREEN : TFT_YELLOW);
  if (timeSynced) {
    String currentTime = getCurrentTime();
    M5.Lcd.println(currentTime.substring(11));
  } else {
    unsigned long uptime = millis() / 1000;
    M5.Lcd.printf("%02lu:%02lu", uptime / 3600, (uptime % 3600) / 60);
  }
  
  // 最后摔倒时间
  if (lastFallTime != "No fall recorded") {
    M5.Lcd.setTextColor(TFT_YELLOW);
    M5.Lcd.setCursor(10, 125);
    M5.Lcd.print("Last fall: ");
    if (timeSynced && lastFallTime.length() > 10) {
      M5.Lcd.println(lastFallTime.substring(11));
    } else {
      M5.Lcd.println(lastFallTime);
    }
  }
  
  // 连接状态
  M5.Lcd.setTextColor(TFT_WHITE);
  M5.Lcd.setCursor(10, 145);
  M5.Lcd.print("WiFi: ");
  M5.Lcd.setTextColor(wifiConnected ? TFT_GREEN : TFT_RED);
  M5.Lcd.println(wifiConnected ? "OK" : "NO");
  
  M5.Lcd.setTextColor(TFT_WHITE);
  M5.Lcd.setCursor(10, 160);
  M5.Lcd.print("Cloud: ");
  M5.Lcd.setTextColor(mqttConnected ? TFT_GREEN : TFT_RED);
  M5.Lcd.println(mqttConnected ? "OK" : "NO");
  
  M5.Lcd.setTextColor(TFT_WHITE);
  M5.Lcd.setCursor(10, 175);
  M5.Lcd.print("BLE: ");
  M5.Lcd.setTextColor(bleConnected ? TFT_GREEN : TFT_YELLOW);
  M5.Lcd.println(bleConnected ? "OK" : "NO");
  
  // 上报计数
  M5.Lcd.setTextColor(TFT_CYAN);
  M5.Lcd.setCursor(10, 190);
  M5.Lcd.print("Reports: ");
  M5.Lcd.println(reportCount);
  
  // 按钮提示
  M5.Lcd.setTextColor(TFT_YELLOW);
  M5.Lcd.setCursor(10, 205);
  if (alarmActive) {
    M5.Lcd.println("A/B: Stop alarm");
  } else {
    M5.Lcd.println("A: Upload data");
  }
}