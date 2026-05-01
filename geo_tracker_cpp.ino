#include <Wire.h>
#include <MPU6050_6Axis_MotionApps20.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <Firebase_ESP_Client.h>

// ================= WIFI + FIREBASE =================
#define WIFI_SSID     "YOUR_WIFI"
#define WIFI_PASSWORD "YOUR_PASSWORD"

#define API_KEY       "YOUR_API_KEY"
#define DATABASE_URL  "https://your-project-id-default-rtdb.firebaseio.com/"

FirebaseData fbdo;
FirebaseConfig config;

// ================= HARDWARE =================
#define GPS_RX 16
#define GPS_TX 17

MPU6050 mpu;
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

// ================= DMP =================
bool dmpReady = false;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;
float ypr[3];

// ================= DATA STRUCT =================
struct SensorData {
  float yaw, pitch, roll;
  float accelX, accelY, accelZ;
  double lat, lng;
  float speed;
  uint8_t sats;
  bool fix;
} data;

// ================= SETUP =================
void setupMPU() {
  Wire.begin(21, 22);
  mpu.initialize();

  if (mpu.dmpInitialize() == 0) {
    mpu.setDMPEnabled(true);
    dmpReady = true;
  }
}

void setupGPS() {
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
}

void setupFirebase() {
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
  }

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;

  Firebase.begin(&config, NULL);
  Firebase.reconnectWiFi(true);
}

void setup() {
  Serial.begin(115200);
  delay(2000);  // 🔥 IMPORTANT

  Serial.println("BOOTING...");

  setupMPU();
  Serial.println("MPU DONE");

  setupGPS();
  Serial.println("GPS DONE");

  setupFirebase();
  Serial.println("FIREBASE DONE");
}

// ================= READ =================
void readIMU() {
  if (!dmpReady) return;

  int16_t ax, ay, az;
  mpu.getAcceleration(&ax, &ay, &az);

  data.accelX = ax / 16384.0;
  data.accelY = ay / 16384.0;
  data.accelZ = az / 16384.0;

  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    data.yaw = ypr[0] * 180 / M_PI;
    data.pitch = ypr[1] * 180 / M_PI;
    data.roll = ypr[2] * 180 / M_PI;
  }
}

void readGPS() {
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  data.fix = gps.location.isValid();
  data.lat = gps.location.lat();
  data.lng = gps.location.lng();
  data.speed = gps.speed.kmph();
  data.sats = gps.satellites.value();
}

// ================= SERIAL JSON =================
void sendSerial() {
  String json = "{";

  json += "\"yaw\":" + String(data.yaw,2) + ",";
  json += "\"pitch\":" + String(data.pitch,2) + ",";
  json += "\"roll\":" + String(data.roll,2) + ",";

  json += "\"accelX\":" + String(data.accelX,2) + ",";
  json += "\"accelY\":" + String(data.accelY,2) + ",";
  json += "\"accelZ\":" + String(data.accelZ,2) + ",";

  json += "\"lat\":" + String(data.lat,6) + ",";
  json += "\"lng\":" + String(data.lng,6) + ",";
  json += "\"speed\":" + String(data.speed,2) + ",";
  json += "\"sats\":" + String(data.sats) + ",";
  json += "\"fix\":" + String(data.fix ? "true" : "false");

  json += "}";

  Serial.println(json);
}

// ================= FIREBASE =================
void sendFirebase() {
  FirebaseJson json;

  json.set("imu/yaw", data.yaw);
  json.set("imu/pitch", data.pitch);
  json.set("imu/roll", data.roll);

  json.set("gps/lat", data.lat);
  json.set("gps/lng", data.lng);
  json.set("gps/speed", data.speed);
  json.set("gps/sats", data.sats);

  Firebase.RTDB.setJSON(&fbdo, "/sensorData", &json);
}

// ================= LOOP =================
void loop() {
  readIMU();
  readGPS();

  sendSerial();     // 🔥 Flask
  // sendFirebase();   // 🔥 Cloud

  delay(1000);
}