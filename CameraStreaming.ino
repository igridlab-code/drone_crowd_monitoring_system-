/*
  XIAO ESP32S3 Sense - Camera Streaming Server
  Corrected pin mapping based on official Seeed documentation
  Board: "XIAO_ESP32S3" in Arduino IDE
*/

#include "esp_camera.h"
#include <WiFi.h>

// ===================
// WiFi Configuration
// ===================
const char* ssid = "oppo";       // <-- CHANGE THIS
const char* password = "bharu2006"; // <-- CHANGE THIS

// ============================
// XIAO ESP32S3 Sense Camera Pins
// (Official Seeed pinout: https://wiki.seeedstudio.com/xiao_esp32s3_pin_multiplexing/)
// ============================
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40  // SDA
#define SIOC_GPIO_NUM     39  // SCL
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13
#define LED_GPIO_NUM      21  // Built-in LED

// ===================
// HTTP Streaming
// ===================
WiFiServer server(80);
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }  // Wait for Serial to connect
  delay(1000);
  
  Serial.println("\n========================================");
  Serial.println("  XIAO ESP32S3 Sense Camera Streamer");
  Serial.println("========================================");

  // --- Check PSRAM (REQUIRED for camera) ---
  if (!psramFound()) {
    Serial.println("ERROR: PSRAM not found! Camera will NOT work.");
    Serial.println("In Arduino IDE: Tools > PSRAM > 'OPI PSRAM'");
    while (true) { delay(1000); }  // Halt
  }
  Serial.printf("PSRAM OK: %d MB\n", ESP.getPsramSize() / (1024 * 1024));

  // --- Camera Configuration ---
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;

  config.xclk_freq_hz = 20000000;        // 20MHz
  config.pixel_format = PIXFORMAT_JPEG;  // JPEG for streaming
  config.frame_size = FRAMESIZE_SVGA;    // 800x600
  config.jpeg_quality = 12;              // 0-63, lower = better
  config.fb_count = 2;                   // Double buffer
  config.grab_mode = CAMERA_GRAB_LATEST; // Always latest frame
  config.fb_location = CAMERA_FB_IN_PSRAM;

  // --- Initialize Camera ---
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED with error 0x%x\n", err);
    Serial.println("Check:");
    Serial.println("1. Camera module is properly connected");
    Serial.println("2. PSRAM is enabled in Arduino IDE");
    Serial.println("3. Correct board selected: XIAO_ESP32S3");
    while (true) { delay(1000); }  // Halt on error
  }
  Serial.println("Camera initialized OK!");

  // --- Camera Settings ---
  sensor_t * s = esp_camera_sensor_get();
  if (s) {
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 0);
    s->set_aec2(s, true);
    s->set_awb_gain(s, true);
    s->set_wb_mode(s, 0);
  }

  // --- WiFi Connection ---
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  WiFi.setSleep(false);
  
  Serial.print("Connecting to WiFi");
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 40) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWiFi FAILED! Check credentials.");
    while (true) { delay(1000); }
  }

  Serial.println("\nWiFi CONNECTED!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());
  Serial.print("Stream URL: http://");
  Serial.print(WiFi.localIP());
  Serial.println("/stream");

  server.begin();
  Serial.println("Server started - Ready!");
}

void loop() {
  // WiFi reconnect watchdog
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi lost! Reconnecting...");
    WiFi.reconnect();
    delay(5000);
    return;
  }

  WiFiClient client = server.available();
  if (!client) {
    delay(10);
    return;
  }

  Serial.println("Client connected");
  unsigned long timeout = millis() + 3000;
  while (client.connected() && !client.available() && millis() < timeout) {
    delay(1);
  }

  if (!client.available()) {
    client.stop();
    return;
  }

  String req = client.readStringUntil('\r');
  Serial.println("Request: " + req);
  while (client.available()) client.read();

  if (req.indexOf("/stream") != -1) {
    sendStream(client);
  } else {
    sendHTML(client);
  }
  
  client.stop();
  Serial.println("Client disconnected");
}

// ===================
// HTML Page
// ===================
void sendHTML(WiFiClient &client) {
  String html = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Drone Camera</title>
  <style>
    body { font-family: Arial; background: #111; color: #fff; text-align: center; margin: 0; padding: 20px; }
    h1 { font-size: 20px; margin-bottom: 10px; }
    img { width: 100%; max-width: 640px; border: 2px solid #444; border-radius: 8px; }
    .info { margin-top: 10px; font-size: 12px; color: #888; }
  </style>
</head>
<body>
  <h1>Drone Crowd Monitor</h1>
  <img src="/stream">
  <div class="info">XIAO ESP32S3 Sense | Live Stream</div>
</body>
</html>
)rawliteral";
  
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html");
  client.println("Connection: close");
  client.println();
  client.println(html);
}

// ===================
// MJPEG Stream
// ===================
void sendStream(WiFiClient &client) {
  camera_fb_t * fb = NULL;
  
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: " + String(_STREAM_CONTENT_TYPE));
  client.println("Access-Control-Allow-Origin: *");
  client.println();

  while (client.connected()) {
    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Capture failed");
      delay(100);
      continue;
    }

    client.print(_STREAM_BOUNDARY);
    client.printf(_STREAM_PART, fb->len);
    client.write(fb->buf, fb->len);
    
    esp_camera_fb_return(fb);
    delay(10);  // Prevent overwhelming client
  }
}