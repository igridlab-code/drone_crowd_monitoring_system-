/*
 * Drone Fall Detection Sensor Node
 * Board: XIAO ESP32S3
 * MODE: SIMULATED SENSORS (for testing without hardware)
 * Also supports real MPU6050 when connected
 */

#include <Wire.h>

// ======== I2C PINS ========
#define I2C_SDA 6
#define I2C_SCL 7

// MPU6050
#define MPU6050_ADDR_A 0x68
#define MPU6050_ADDR_B 0x69
#define MPU6050_PWR_MGMT_1 0x6B
#define MPU6050_ACCEL_XOUT_H 0x3B

// ======== PINS ========
#define LED_STATUS 2
#define BUZZER_PIN 4
#define BUTTON_EMERGENCY 5

// GPS UART2
#define GPS_RX 16
#define GPS_TX 17

// ======== CONSTANTS ========
#define SAMPLE_RATE_HZ 50
#define FALL_THRESHOLD_G 2.5
#define FREE_FALL_THRESHOLD 0.3
#define TILT_THRESHOLD_DEG 60
#define ALTITUDE_MIN_CM 100
#define BUFFER_SIZE 10
#define GPS_BUFFER_SIZE 128

// ======== GLOBALS ========
HardwareSerial gpsSerial(2);

struct SensorData {
  float accelX, accelY, accelZ;
  float gyroX, gyroY, gyroZ;
  float pitch, roll;
  float altitude;
  float gpsLat, gpsLon;
  float gpsAlt;
  int satellites;
  bool gpsValid;
  bool fallDetected;
  bool freeFall;
  bool droneStable;
  bool mpuReady;
  bool tofReady;
  bool simMode;
  unsigned long timestamp;
};

SensorData currentData;
SensorData buffer[BUFFER_SIZE];
int bufferIndex = 0;

char gpsBuffer[GPS_BUFFER_SIZE];
int gpsBufferIndex = 0;

enum FallState { STATE_NORMAL, STATE_FREE_FALL, STATE_IMPACT, STATE_RECOVERY };
FallState fallState = STATE_NORMAL;
unsigned long fallStartTime = 0;
unsigned long impactTime = 0;

unsigned long lastSampleTime = 0;
unsigned long lastSendTime = 0;
const unsigned long SAMPLE_INTERVAL = 1000 / SAMPLE_RATE_HZ;
const unsigned long SEND_INTERVAL = 1000;

float accelMagBuffer[5] = {0};
int accelMagIndex = 0;

uint8_t mpuAddr = 0;

// Simulation variables
float simPitch = 0, simRoll = 0;
float simAlt = 200.0;
unsigned long simCounter = 0;

// ======== SETUP ========
void setup() {
  Serial.begin(115200);
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  
  pinMode(LED_STATUS, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(BUTTON_EMERGENCY, INPUT_PULLUP);
  
  delay(1000);
  Serial.println("\n========================================");
  Serial.println("DRONE_FALL_DETECTION_INIT");
  Serial.println("========================================");

  // Try I2C
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  delay(100);

  Serial.println("\n--- I2C SCAN ---");
  int foundCount = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found device at 0x");
      Serial.println(addr, HEX);
      foundCount++;
      if (addr == MPU6050_ADDR_A || addr == MPU6050_ADDR_B) {
        mpuAddr = addr;
        currentData.mpuReady = true;
      }
      if (addr == 0x29) currentData.tofReady = true;
    }
  }

  if (foundCount == 0) {
    Serial.println("NO I2C DEVICES FOUND");
    Serial.println("Running in SIMULATION MODE");
    Serial.println("Connect MPU6050 to D4(SDA=GPIO6) and D5(SCL=GPIO7)");
    currentData.simMode = true;
    currentData.mpuReady = false;
    currentData.tofReady = false;
  } else {
    currentData.simMode = false;
    if (currentData.mpuReady) {
      if (!initMPU6050()) {
        Serial.println("MPU6050 init failed, switching to SIM");
        currentData.simMode = true;
        currentData.mpuReady = false;
      }
    }
  }

  Serial.println("\n========================================");
  Serial.println("DRONE_FALL_DETECTION_READY");
  Serial.println(currentData.simMode ? "MODE: SIMULATED" : "MODE: REAL_SENSORS");
  Serial.println("========================================\n");

  digitalWrite(LED_STATUS, HIGH);
}

// ======== MPU6050 INIT ========
bool initMPU6050() {
  if (mpuAddr == 0) return false;
  Wire.beginTransmission(mpuAddr);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) return false;
  delay(10);
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x75);
  Wire.endTransmission(false);
  Wire.requestFrom(mpuAddr, (uint8_t)1);
  if (!Wire.available()) return false;
  uint8_t whoAmI = Wire.read();
  if (whoAmI != 0x68 && whoAmI != 0x69 && whoAmI != 0x98) return false;
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission(true);
  return true;
}

// ======== READ REAL MPU6050 ========
void readMPU6050() {
  if (!currentData.mpuReady || mpuAddr == 0) return;
  int16_t ax, ay, az, gx, gy, gz;
  Wire.beginTransmission(mpuAddr);
  Wire.write(MPU6050_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return;
  uint8_t bytesRead = Wire.requestFrom(mpuAddr, (uint8_t)14, (uint8_t)true);
  if (bytesRead < 14) return;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  currentData.accelX = ax / 16384.0 * 9.81;
  currentData.accelY = ay / 16384.0 * 9.81;
  currentData.accelZ = az / 16384.0 * 9.81;
  currentData.gyroX = gx / 131.0;
  currentData.gyroY = gy / 131.0;
  currentData.gyroZ = gz / 131.0;
  currentData.pitch = atan2(-currentData.accelX, sqrt(currentData.accelY*currentData.accelY + currentData.accelZ*currentData.accelZ)) * 180.0 / PI;
  currentData.roll = atan2(currentData.accelY, currentData.accelZ) * 180.0 / PI;
}

// ======== SIMULATE SENSORS ========
void simulateSensors() {
  simCounter++;
  
  // Normal hovering: small oscillations
  simPitch = 2.0 * sin(simCounter * 0.1);
  simRoll = 1.5 * cos(simCounter * 0.08);
  
  // Normal gravity
  currentData.accelX = 9.81 * sin(simPitch * PI / 180.0);
  currentData.accelY = 9.81 * sin(simRoll * PI / 180.0);
  currentData.accelZ = 9.81 * cos(simPitch * PI / 180.0) * cos(simRoll * PI / 180.0);
  
  currentData.gyroX = simPitch * 0.5;
  currentData.gyroY = simRoll * 0.5;
  currentData.gyroZ = 0.1;
  
  currentData.pitch = simPitch;
  currentData.roll = simRoll;
  
  // Simulate altitude drift
  simAlt = 200.0 + 5.0 * sin(simCounter * 0.02);
  currentData.altitude = simAlt;
  
  // Every 15 seconds, simulate a fall for testing
  unsigned long cycle = simCounter % 750;  // ~15 sec at 50Hz
  if (cycle > 700 && cycle < 720) {
    // Free fall phase
    currentData.accelX = 0.1;
    currentData.accelY = 0.1;
    currentData.accelZ = 0.2;
    currentData.freeFall = true;
  } else if (cycle == 720) {
    // Impact
    currentData.accelX = 15.0;
    currentData.accelY = 10.0;
    currentData.accelZ = 25.0;
    currentData.fallDetected = true;
    triggerAlarm();
  } else if (cycle > 730) {
    // Recovery
    currentData.fallDetected = false;
    currentData.freeFall = false;
  }
}

// ======== VL53L0X ========
void readVL53L0X() {
  if (!currentData.tofReady) {
    if (!currentData.simMode) currentData.altitude = -1;
    return;
  }
  Wire.beginTransmission(0x29);
  Wire.write(0x01);
  Wire.write(0x01);
  Wire.endTransmission();
  delay(25);
  Wire.beginTransmission(0x29);
  Wire.write(0x14);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)0x29, (uint8_t)2);
  if (Wire.available() < 2) {
    currentData.altitude = -1;
    return;
  }
  uint16_t range = (Wire.read() << 8) | Wire.read();
  currentData.altitude = (range == 0 || range > 8000) ? -1 : range / 10.0;
}

// ======== GPS ========
void readGPS() {
  while (gpsSerial.available() > 0) {
    char c = gpsSerial.read();
    if (c == '$') {
      gpsBufferIndex = 0;
      gpsBuffer[gpsBufferIndex++] = c;
    } else if (gpsBufferIndex > 0 && gpsBufferIndex < GPS_BUFFER_SIZE - 1) {
      gpsBuffer[gpsBufferIndex++] = c;
      if (c == '\n' || c == '\r') {
        gpsBuffer[gpsBufferIndex] = '\0';
        parseNMEA(gpsBuffer);
        gpsBufferIndex = 0;
      }
    }
  }
}

void parseNMEA(char* nmea) {
  if (strstr(nmea, "GGA") != NULL) parseGGA(nmea);
}

void parseGGA(char* nmea) {
  char* token;
  char* saveptr;
  int field = 0;
  float latDeg = 0, latMin = 0, lonDeg = 0, lonMin = 0;
  char latDir = 'N', lonDir = 'E';
  token = strtok_r(nmea, ",", &saveptr);
  while (token != NULL) {
    switch (field) {
      case 2:
        if (strlen(token) >= 4) {
          char degStr[3] = {token[0], token[1], '\0'};
          latDeg = atof(degStr);
          latMin = atof(token + 2);
        }
        break;
      case 3:
        if (strlen(token) > 0) latDir = token[0];
        break;
      case 4:
        if (strlen(token) >= 5) {
          char degStr[4] = {token[0], token[1], token[2], '\0'};
          lonDeg = atof(degStr);
          lonMin = atof(token + 3);
        }
        break;
      case 5:
        if (strlen(token) > 0) lonDir = token[0];
        break;
      case 6:
        currentData.gpsValid = (atoi(token) > 0);
        break;
      case 7:
        currentData.satellites = atoi(token);
        break;
      case 9:
        currentData.gpsAlt = atof(token);
        break;
    }
    field++;
    token = strtok_r(NULL, ",", &saveptr);
  }
  if (currentData.gpsValid) {
    currentData.gpsLat = latDeg + latMin / 60.0;
    if (latDir == 'S') currentData.gpsLat = -currentData.gpsLat;
    currentData.gpsLon = lonDeg + lonMin / 60.0;
    if (lonDir == 'W') currentData.gpsLon = -currentData.gpsLon;
  }
}

// ======== FALL DETECTION ========
void processFallDetection() {
  if (currentData.simMode) {
    // Sim mode already sets fall flags in simulateSensors()
    currentData.droneStable = (abs(currentData.pitch) < TILT_THRESHOLD_DEG) &&
                               (abs(currentData.roll) < TILT_THRESHOLD_DEG);
    return;
  }

  if (!currentData.mpuReady) {
    currentData.fallDetected = false;
    currentData.freeFall = false;
    currentData.droneStable = true;
    return;
  }

  float accelMag = sqrt(
    currentData.accelX * currentData.accelX +
    currentData.accelY * currentData.accelY +
    currentData.accelZ * currentData.accelZ
  );
  float accelG = accelMag / 9.81;

  accelMagBuffer[accelMagIndex] = accelG;
  accelMagIndex = (accelMagIndex + 1) % 5;
  float avgAccelG = 0;
  for (int i = 0; i < 5; i++) avgAccelG += accelMagBuffer[i];
  avgAccelG /= 5.0;

  currentData.droneStable = (abs(currentData.pitch) < TILT_THRESHOLD_DEG) &&
                            (abs(currentData.roll) < TILT_THRESHOLD_DEG);

  switch (fallState) {
    case STATE_NORMAL:
      if (avgAccelG < FREE_FALL_THRESHOLD) {
        fallState = STATE_FREE_FALL;
        fallStartTime = millis();
        currentData.freeFall = true;
      } else if (avgAccelG > FALL_THRESHOLD_G) {
        fallState = STATE_IMPACT;
        impactTime = millis();
        currentData.fallDetected = true;
        triggerAlarm();
      }
      break;
    case STATE_FREE_FALL:
      if (avgAccelG > FALL_THRESHOLD_G) {
        fallState = STATE_IMPACT;
        impactTime = millis();
        currentData.fallDetected = true;
        triggerAlarm();
      } else if (millis() - fallStartTime > 2000) {
        fallState = STATE_NORMAL;
        currentData.freeFall = false;
      }
      break;
    case STATE_IMPACT:
      if (millis() - impactTime > 3000) fallState = STATE_RECOVERY;
      break;
    case STATE_RECOVERY:
      if (millis() - impactTime > 5000) {
        fallState = STATE_NORMAL;
        currentData.fallDetected = false;
        currentData.freeFall = false;
      }
      break;
  }

  if (currentData.altitude > 0 && currentData.altitude < ALTITUDE_MIN_CM && currentData.altitude != -1) {
    if (!currentData.droneStable) currentData.fallDetected = true;
  }
}

void storeBuffer() {
  buffer[bufferIndex] = currentData;
  bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;
}

// ======== TELEMETRY ========
void sendTelemetry() {
  Serial.print("{");
  Serial.print("\"t\":"); Serial.print(currentData.timestamp);
  Serial.print(",\"ax\":"); Serial.print(currentData.accelX, 2);
  Serial.print(",\"ay\":"); Serial.print(currentData.accelY, 2);
  Serial.print(",\"az\":"); Serial.print(currentData.accelZ, 2);
  Serial.print(",\"gx\":"); Serial.print(currentData.gyroX, 2);
  Serial.print(",\"gy\":"); Serial.print(currentData.gyroY, 2);
  Serial.print(",\"gz\":"); Serial.print(currentData.gyroZ, 2);
  Serial.print(",\"pitch\":"); Serial.print(currentData.pitch, 2);
  Serial.print(",\"roll\":"); Serial.print(currentData.roll, 2);
  Serial.print(",\"alt\":"); Serial.print(currentData.altitude, 1);
  Serial.print(",\"lat\":"); Serial.print(currentData.gpsLat, 6);
  Serial.print(",\"lon\":"); Serial.print(currentData.gpsLon, 6);
  Serial.print(",\"gpsAlt\":"); Serial.print(currentData.gpsAlt, 2);
  Serial.print(",\"sats\":"); Serial.print(currentData.satellites);
  Serial.print(",\"fall\":"); Serial.print(currentData.fallDetected ? "1" : "0");
  Serial.print(",\"ff\":"); Serial.print(currentData.freeFall ? "1" : "0");
  Serial.print(",\"stable\":"); Serial.print(currentData.droneStable ? "1" : "0");
  Serial.print(",\"mpu\":"); Serial.print(currentData.mpuReady ? "1" : "0");
  Serial.print(",\"tof\":"); Serial.print(currentData.tofReady ? "1" : "0");
  Serial.print(",\"sim\":"); Serial.print(currentData.simMode ? "1" : "0");
  Serial.println("}");
}

// ======== ALARM ========
void triggerAlarm() {
  for (int i = 0; i < 3; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(100);
    digitalWrite(BUZZER_PIN, LOW);
    delay(100);
  }
  Serial.println("ALERT:FALL_DETECTED");
}

void sendEmergencyAlert(const char* reason) {
  Serial.print("EMERGENCY:{\"reason\":\"");
  Serial.print(reason);
  Serial.print("\",\"lat\":"); Serial.print(currentData.gpsLat, 6);
  Serial.print(",\"lon\":"); Serial.print(currentData.gpsLon, 6);
  Serial.print(",\"alt\":"); Serial.print(currentData.altitude, 1);
  Serial.println("}");
}

// ======== STATUS LED ========
void updateStatusLED() {
  static unsigned long lastBlink = 0;
  if (currentData.fallDetected) {
    if (millis() - lastBlink > 100) { lastBlink = millis(); digitalWrite(LED_STATUS, !digitalRead(LED_STATUS)); }
  } else if (!currentData.droneStable) {
    if (millis() - lastBlink > 500) { lastBlink = millis(); digitalWrite(LED_STATUS, !digitalRead(LED_STATUS)); }
  } else {
    if (millis() - lastBlink > 1000) { lastBlink = millis(); digitalWrite(LED_STATUS, !digitalRead(LED_STATUS)); }
  }
}

// ======== MAIN LOOP ========
void loop() {
  unsigned long currentTime = millis();

  if (digitalRead(BUTTON_EMERGENCY) == LOW) {
    sendEmergencyAlert("MANUAL_TRIGGER");
    delay(1000);
  }

  if (currentTime - lastSampleTime >= SAMPLE_INTERVAL) {
    lastSampleTime = currentTime;
    if (currentData.simMode) {
      simulateSensors();
    } else {
      readMPU6050();
      readVL53L0X();
    }
    processFallDetection();
    storeBuffer();
    currentData.timestamp = millis();
  }

  if (currentTime - lastSendTime >= SEND_INTERVAL) {
    lastSendTime = currentTime;
    sendTelemetry();
  }

  readGPS();
  updateStatusLED();
}