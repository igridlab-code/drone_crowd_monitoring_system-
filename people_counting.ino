#include "esp_camera.h"
#include <WiFi.h>

const char* ssid = "IG_TPlink";
const char* password = "1234admin";

// XIAO ESP32S3 Pins (OV2640)
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define V_SYNC_GPIO_NUM   38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

WiFiServer server(80);

// Pre-allocated buffer to avoid String fragmentation
char frameHeader[128];

void handleStream(WiFiClient client) {
    const char* response = "HTTP/1.1 200 OK\r\n"
                          "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                          "Access-Control-Allow-Origin: *\r\n"  // For web browser access
                          "\r\n";
    client.print(response);

    while (client.connected()) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) {
            Serial.println("Camera capture failed");
            break;
        }

        // Use snprintf for safe, non-allocating formatting
        int headerLen = snprintf(frameHeader, sizeof(frameHeader),
            "--frame\r\n"
            "Content-Type: image/jpeg\r\n"
            "Content-Length: %zu\r\n"
            "\r\n", fb->len);

        if (client.write((uint8_t*)frameHeader, headerLen) != headerLen) {
            esp_camera_fb_return(fb);
            break;
        }
        
        if (client.write(fb->buf, fb->len) != fb->len) {
            esp_camera_fb_return(fb);
            break;
        }
        
        if (client.write((uint8_t*)"\r\n", 2) != 2) {
            esp_camera_fb_return(fb);
            break;
        }
        
        esp_camera_fb_return(fb);
        
        // Yield to WiFi stack; adjust for your YOLO inference latency
        // If YOLO takes ~100ms, this delay keeps ESP from overwhelming the buffer
        delay(30);  // ~30 FPS cap, adjust based on your needs
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Starting...");

    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sscb_sda = SIOD_GPIO_NUM;
    config.pin_sscb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.pin_vsync = V_SYNC_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_VGA;      // 640x480 — good balance for YOLO
    config.jpeg_quality = 12;               // 0-63, lower is better quality
    config.fb_count = 2;                    // Double buffer
    config.grab_mode = CAMERA_GRAB_LATEST;  // Always get newest frame (drops old ones)

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed: 0x%x\n", err);
        return;
    }
    Serial.println("Camera initialized");

    // Optional: reduce quality if PSRAM is tight
    // sensor_t* s = esp_camera_sensor_get();
    // s->set_quality(s, 15);

    WiFi.begin(ssid, password);
    Serial.print("Connecting to WiFi");
    
    int retries = 0;
    while (WiFi.status() != WL_CONNECTED && retries < 40) {
        delay(500);
        Serial.print(".");
        retries++;
    }
    
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("\nWiFi connection failed!");
        return;
    }
    
    Serial.printf("\nConnected! IP: %s\n", WiFi.localIP().toString().c_str());
    server.begin();
}

void loop() {
    WiFiClient client = server.available();
    if (!client) return;

    Serial.printf("Client connected from %s\n", client.remoteIP().toString().c_str());
    
    String request = "";
    unsigned long timeout = millis() + 3000;  // 3s timeout for headers
    
    while (client.connected() && millis() < timeout) {
        if (!client.available()) {
            delay(1);
            continue;
        }
        
        char c = client.read();
        request += c;
        
        // Check for end of HTTP headers
        if (request.endsWith("\r\n\r\n")) {
            if (request.indexOf("GET /stream") >= 0) {
                handleStream(client);
            } else {
                // Respond to other requests (root page, favicon, etc.)
                client.println("HTTP/1.1 302 Found");
                client.println("Location: /stream");
                client.println("Connection: close");
                client.println();
            }
            break;
        }
        
        // Prevent buffer overflow attacks
        if (request.length() > 1024) break;
    }
    
    client.stop();
    Serial.println("Client disconnected");
}