/**
 * ==================================================================================
 *  PROJET PFE — ESP32-CAM Smart Home (fichier unique Arduino IDE)
 *  AI Thinker ESP32-CAM | Flux vidéo web + capture MQTT sur alertes
 * ==================================================================================
 *
 *  FONCTIONS :
 *  - Flux MJPEG en direct : http://<IP_ESP32-CAM>/stream
 *  - Photo JPEG : http://<IP_ESP32-CAM>/capture
 *  - Écoute MQTT alertes (incendie, fumée, pluie, RFID) → capture auto
 *  - Commande manuelle : topic smarthome/commands/camera/capture
 *
 *  BIBLIOTHÈQUES :
 *    esp32-camera (inclus ESP32) | WiFi | PubSubClient | ArduinoJson
 *
 *  CARTE : AI Thinker ESP32-CAM | Moniteur série : 115200
 *  Partition : Huge APP (3MB) recommandée
 * ==================================================================================
 */

#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include <PubSubClient.h>
#include <ArduinoJson.h>

// ================================================================================
//  CONFIGURATION — MODIFIEZ ICI
// ================================================================================
const char* WIFI_SSID     = "VOTRE_WIFI";
const char* WIFI_PASSWORD = "VOTRE_MOT_DE_PASSE";
const char* MQTT_HOST     = "192.168.1.197";
const int   MQTT_PORT     = 1883;
const char* MQTT_CLIENT   = "esp32-cam-01";

#define TOPIC_ALERT_SUB   "smarthome/alerts/#"
#define TOPIC_CAPTURE_CMD "smarthome/commands/camera/capture"
#define TOPIC_CAPTURE_EVT "smarthome/camera/capture"

// Brochage AI Thinker ESP32-CAM
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define PART_BOUNDARY     "123456789000000000000987654321"
#define STREAM_CONTENT_TYPE "multipart/x-mixed-replace;boundary=" PART_BOUNDARY

// ================================================================================
//  VARIABLES GLOBALES
// ================================================================================
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
httpd_handle_t streamHttpd = NULL;
httpd_handle_t cameraHttpd = NULL;

unsigned long lastCaptureMs = 0;
const unsigned long CAPTURE_COOLDOWN_MS = 10000;

// ================================================================================
//  CAMERA
// ================================================================================
bool initCamera() {
  camera_config_t config;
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
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = 12;
  config.fb_count = 2;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    config.jpeg_quality = 10;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size = FRAMESIZE_SVGA;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[CAM] Init erreur 0x%x\n", err);
    return false;
  }
  return true;
}

// ================================================================================
//  SERVEUR WEB — FLUX + CAPTURE
// ================================================================================
static esp_err_t captureHandler(httpd_req_t* req) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  esp_err_t res = httpd_resp_send(req, (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t streamHandler(httpd_req_t* req) {
  camera_fb_t* fb = NULL;
  esp_err_t res = ESP_OK;
  char partBuf[128];

  res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("[CAM] Echec capture frame");
      res = ESP_FAIL;
      break;
    }

    size_t hlen = snprintf(partBuf, sizeof(partBuf),
      "--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
      PART_BOUNDARY, fb->len);

    res = httpd_resp_send_chunk(req, partBuf, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, "\r\n", 2);
    esp_camera_fb_return(fb);

    if (res != ESP_OK) break;
  }
  return res;
}

static esp_err_t indexHandler(httpd_req_t* req) {
  const char* html =
    "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
    "<title>ESP32-CAM Smart Home</title>"
    "<style>body{font-family:sans-serif;background:#111;color:#eee;text-align:center}"
    "img{max-width:100%;border:2px solid #0f0;border-radius:8px}</style></head><body>"
    "<h1>ESP32-CAM — Surveillance Smart Home</h1>"
    "<img src='/stream' alt='flux video'>"
    "<p><a href='/capture' style='color:#0f0'>Capturer une photo</a></p>"
    "</body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;
  config.max_uri_handlers = 8;

  if (httpd_start(&cameraHttpd, &config) == ESP_OK) {
    httpd_uri_t indexUri  = { .uri = "/",         .method = HTTP_GET, .handler = indexHandler,   .user_ctx = NULL };
    httpd_uri_t captureUri = { .uri = "/capture",  .method = HTTP_GET, .handler = captureHandler, .user_ctx = NULL };
    httpd_uri_t streamUri  = { .uri = "/stream",   .method = HTTP_GET, .handler = streamHandler,  .user_ctx = NULL };
    httpd_register_uri_handler(cameraHttpd, &indexUri);
    httpd_register_uri_handler(cameraHttpd, &captureUri);
    httpd_register_uri_handler(cameraHttpd, &streamUri);
    Serial.println("[CAM] Serveur web demarre");
  }
}

// ================================================================================
//  MQTT — CAPTURE SUR ALERTE
// ================================================================================
bool captureAndNotify(const char* reason) {
  if (millis() - lastCaptureMs < CAPTURE_COOLDOWN_MS) return false;
  lastCaptureMs = millis();

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;

  Serial.printf("[CAM] Capture %u octets — %s\n", fb->len, reason);

  StaticJsonDocument<256> doc;
  doc["event"] = reason;
  doc["size"] = fb->len;
  doc["device"] = MQTT_CLIENT;
  doc["stream_url"] = "http://" + WiFi.localIP().toString() + "/stream";
  doc["capture_url"] = "http://" + WiFi.localIP().toString() + "/capture";
  char buf[256];
  serializeJson(doc, buf, sizeof(buf));
  if (mqtt.connected()) mqtt.publish(TOPIC_CAPTURE_EVT, buf, false);

  esp_camera_fb_return(fb);
  return true;
}

void mqttCallback(char* topic, byte* payload, unsigned int len) {
  char msg[384];
  size_t n = min(len, (unsigned int)383);
  memcpy(msg, payload, n);
  msg[n] = '\0';

  String t = String(topic);

  if (t.indexOf("alerts") >= 0) {
    StaticJsonDocument<384> doc;
    if (deserializeJson(doc, msg) == DeserializationError::Ok) {
      const char* type = doc["type"] | "alert";
      const char* sev  = doc["severity"] | "info";
      if (strcmp(sev, "critical") == 0 ||
          strcmp(type, "fire") == 0 ||
          strcmp(type, "smoke_high") == 0 ||
          strcmp(type, "rain") == 0 ||
          strcmp(type, "rfid_denied") == 0) {
        captureAndNotify(type);
      }
    }
  }

  if (t.indexOf("capture") >= 0) {
    captureAndNotify("manual");
  }
}

void mqttConnect() {
  static unsigned long lastTry = 0;
  if (mqtt.connected() || millis() - lastTry < 3000) return;
  lastTry = millis();
  if (mqtt.connect(MQTT_CLIENT)) {
    mqtt.subscribe(TOPIC_ALERT_SUB);
    mqtt.subscribe(TOPIC_CAPTURE_CMD);
    Serial.println("[MQTT] Connecte");
  }
}

void wifiConnect() {
  if (WiFi.status() == WL_CONNECTED) return;
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[WiFi] Connexion");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("[WiFi] IP: " + WiFi.localIP().toString());
  }
}

// ================================================================================
//  SETUP & LOOP
// ================================================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32-CAM Smart Home — PFE ===");

  if (!initCamera()) {
    Serial.println("[CAM] ERREUR initialisation camera");
    return;
  }

  wifiConnect();
  mqtt.setClient(wifiClient);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(512);
  mqttConnect();

  startCameraServer();

  Serial.println("----------------------------------------");
  Serial.println(" Flux live  : http://" + WiFi.localIP().toString() + "/stream");
  Serial.println(" Photo JPEG : http://" + WiFi.localIP().toString() + "/capture");
  Serial.println(" Page web   : http://" + WiFi.localIP().toString() + "/");
  Serial.println("----------------------------------------");
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) wifiConnect();
  mqttConnect();
  if (mqtt.connected()) mqtt.loop();
  delay(10);
}
