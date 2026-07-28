/**
 * ==================================================================================
 *  PROJET PFE — Maison intelligente solaire (fichier unique Arduino IDE)
 *  ESP32 DevKit V1 | Wi-Fi | MQTT | Telegram | Plateforme web Smart Home
 * ==================================================================================
 *
 *  FONCTIONS :
 *  - Incendie : MQ-2 + capteur FLAMME → alarme, servo pompe, LED rouge, buzzer
 *  - 4 SERVOS : habits | pompe | orientation capteur flamme | porte RFID
 *  - DHT22, pluie, ultrason (présence ~20 cm), RFID, énergie solaire/batterie, LCD 16x2
 *  - Éclairage auto via HC-SR04 (15–25 cm devant la porte)
 *  - MQTT + alertes Telegram + topic smarthome/alerts/event
 *
 *  BIBLIOTHÈQUES (Gestionnaire Arduino) :
 *    PubSubClient | DHT sensor library + Adafruit Unified Sensor | MFRC522
 *    ESP32Servo | LiquidCrystal I2C | ArduinoJson 6.x
 *
 *  CARTE : ESP32 Dev Module | Moniteur série : 115200
 * ==================================================================================
 */

#include <WiFi.h>
#include <WiFiClient.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <SPI.h>
#include <MFRC522.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ArduinoJson.h>

// ================================================================================
//  CONFIGURATION — MODIFIEZ ICI AVANT FLASH
// ================================================================================
const char* WIFI_SSID     = "VOTRE_WIFI";
const char* WIFI_PASSWORD = "VOTRE_MOT_DE_PASSE";

const char* MQTT_HOST     = "192.168.1.197";   // IP du PC (ipconfig) où tourne Mosquitto
const int   MQTT_PORT     = 1883;
const char* MQTT_USER     = "";
const char* MQTT_PASS     = "";
const char* DEVICE_ID     = "esp32-maison-01";

// Telegram → alertes sur votre téléphone
#define USE_TELEGRAM        true
const char* TELEGRAM_TOKEN = "VOTRE_TOKEN_TELEGRAM";
const char* TELEGRAM_CHAT  = "VOTRE_CHAT_ID";

// Cartes RFID autorisées (UID en MAJUSCULES, sans espaces)
const char* RFID_OK[] = { "A1B2C3D4", "12345678", "DEADBEEF" };
const int RFID_OK_COUNT = 3;

// Seuils MQ-2 (ADC 12 bits, air propre souvent 250-450)
#define MQ2_WARN        700
#define MQ2_ALARM       1200
#define MQ2_FIRE        1800

// Présence porte : allumage auto à ~20 cm (tolérance ±5 cm)
#define US_DIST_MIN     15.0f
#define US_DIST_MAX     25.0f

// Batterie 12V via diviseur 100k + 27k
#define BAT_V_MAX       14.4f
#define BAT_V_MIN       11.0f
#define BAT_LOW_PCT     25
#define BAT_CRIT_PCT    10

// Délais (millis)
#define MS_DHT          5000
#define MS_SENSORS      2000
#define MS_SMOKE        400
#define MS_LCD          1000
#define MS_MQTT_PUB     3000
#define MS_STATUS       10000
#define MS_LIGHT_OFF    120000
#define MS_DOOR_OPEN    5000
#define MS_RAIN_DEB     3000
#define MS_ALERT_COOL   300000
#define MS_FLAME_SCAN   80
#define MS_PUMP_MAX     60000

// Angles servos (0-180° — calibrez selon votre mécanique)
#define ANG_CLOTHES_OUT     10
#define ANG_CLOTHES_IN      170
#define ANG_PUMP_OFF        0
#define ANG_PUMP_ON         90
#define ANG_FLAME_IDLE      90
#define ANG_FLAME_SCAN_MIN  45
#define ANG_FLAME_SCAN_MAX  135
#define ANG_DOOR_CLOSED     0
#define ANG_DOOR_OPEN       85

// ================================================================================
//  BRANCHEMENTS GPIO — ESP32 DevKit V1 (sans conflit SPI RFID)
// ================================================================================
#define PIN_DHT           4
#define PIN_MQ2           34
#define PIN_FLAME         35      // KY-026 : LOW = flamme (GPIO input-only OK)
#define PIN_RAIN          32      // LOW = pluie
#define PIN_US_TRIG       17      // HC-SR04 (évite SPI 18/19)
#define PIN_US_ECHO       2
#define PIN_MAINS         39      // HIGH = secteur présent
#define PIN_BAT_ADC       36
#define PIN_SOLAR_ADC     33

#define PIN_RFID_SS       5
#define PIN_RFID_RST      16

#define PIN_RELAY_LIGHT   26
#define PIN_SERVO_CLOTHES 13
#define PIN_SERVO_PUMP    14
#define PIN_SERVO_FLAME   12
#define PIN_SERVO_DOOR    15
#define PIN_BUZZER        25
#define PIN_LED_RED       27      // LED rouge alerte

#define LCD_COLS          16
#define LCD_ROWS          2
#define PIN_LCD_SDA       21
#define PIN_LCD_SCL       22

// Topics MQTT
#define T_TEMP    "smarthome/sensors/temperature"
#define T_HUM     "smarthome/sensors/humidity"
#define T_SMOKE   "smarthome/sensors/smoke"
#define T_FIRE    "smarthome/sensors/fire"
#define T_PRES    "smarthome/sensors/presence"
#define T_RAIN    "smarthome/sensors/rain"
#define T_DIST    "smarthome/sensors/distance"
#define T_RFID    "smarthome/sensors/rfid"
#define T_LIGHT   "smarthome/actuators/light/state"
#define T_PUMP    "smarthome/actuators/pump/state"
#define T_SERVO   "smarthome/actuators/servo/position"
#define T_DOOR    "smarthome/actuators/door/state"
#define T_PWR     "smarthome/power/mode"
#define T_BAT     "smarthome/power/battery"
#define T_SOLAR   "smarthome/power/solar"
#define T_STATUS  "smarthome/system/status"
#define T_ALERT   "smarthome/alerts/event"
#define T_CMD     "smarthome/commands/#"

// ================================================================================
//  OBJETS GLOBAUX
// ================================================================================
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
DHT dht(PIN_DHT, DHT22);
MFRC522 rfid(PIN_RFID_SS, PIN_RFID_RST);
LiquidCrystal_I2C lcd(0x27, LCD_COLS, LCD_ROWS);

Servo servoClothes;
Servo servoPump;
Servo servoFlame;
Servo servoDoor;

struct {
  float temp = NAN, hum = NAN, distance = -1;
  int smoke = 0;
  bool flame = false, fire = false, rain = false, usPres = false;
  bool lightOn = false, pumpOn = false, doorOpen = false, alertLed = false;
  int angClothes = 90, angPump = 0, angFlame = 90, angDoor = 0;
  float batV = 0, solarV = 0, batPct = 100;
  bool mains = true;
  String pwrMode = "mains";
  String rfidUid;
  bool wifiOk = false, mqttOk = false;
  int rssi = 0;
  String ip;
  unsigned long bootMs = 0;
  bool dhtOk = true;
} ST;

unsigned long tDht, tSens, tSmoke, tLcd, tPub, tStat, tWifi, tDoorClose;
unsigned long tPumpStart, tAlertCool[12], tAlertLedOff;
int buzzPulses = 0;
bool buzzOn = false;
unsigned long tBuzz, tFlameScan, lastMotion;
bool fireActive = false, rainDone = false, flameScanDir = true;
bool autoLight = true;

// ================================================================================
//  OUTILS
// ================================================================================
float readVoltage(int pin) {
  uint32_t s = 0;
  for (int i = 0; i < 16; i++) { s += analogRead(pin); delayMicroseconds(150); }
  float vadc = (s / 16.0f) / 4095.0f * 3.3f;
  return vadc * (127.0f / 27.0f);
}

float readUltrasonCm() {
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);
  long d = pulseIn(PIN_US_ECHO, HIGH, 28000);
  if (d <= 0) return -1;
  return d * 0.034f / 2.0f;
}

void setRelayLight(bool on) {
  ST.lightOn = on;
  digitalWrite(PIN_RELAY_LIGHT, on ? LOW : HIGH);
}

void setAlertLed(bool on, unsigned long durationMs = 0) {
  ST.alertLed = on;
  digitalWrite(PIN_LED_RED, on ? HIGH : LOW);
  tAlertLedOff = durationMs ? millis() + durationMs : 0;
}

void writeServo(Servo& s, int& stored, int angle) {
  angle = constrain(angle, 0, 180);
  stored = angle;
  s.write(angle);
}

void setPump(bool on) {
  ST.pumpOn = on;
  writeServo(servoPump, ST.angPump, on ? ANG_PUMP_ON : ANG_PUMP_OFF);
  if (on) tPumpStart = millis();
  else tPumpStart = 0;
}

void setDoor(bool open) {
  ST.doorOpen = open;
  writeServo(servoDoor, ST.angDoor, open ? ANG_DOOR_OPEN : ANG_DOOR_CLOSED);
  if (open) tDoorClose = millis() + MS_DOOR_OPEN;
  else tDoorClose = 0;
}

void setClothesOut() { writeServo(servoClothes, ST.angClothes, ANG_CLOTHES_OUT); }
void setClothesIn()  { writeServo(servoClothes, ST.angClothes, ANG_CLOTHES_IN); }

void buzzerTick() {
  if (buzzPulses <= 0) {
    digitalWrite(PIN_BUZZER, LOW);
    if (!ST.fire && !ST.rain) setAlertLed(false);
    return;
  }
  if (millis() - tBuzz >= 150) {
    tBuzz = millis();
    buzzOn = !buzzOn;
    digitalWrite(PIN_BUZZER, buzzOn ? HIGH : LOW);
    setAlertLed(buzzOn);
    if (!buzzOn) buzzPulses--;
  }
}

void startBuzzer(int n) {
  buzzPulses = n;
  tBuzz = millis();
  setAlertLed(true);
}

void flameServoScan() {
  if (millis() - tFlameScan < MS_FLAME_SCAN) return;
  tFlameScan = millis();
  static int a = ANG_FLAME_IDLE;
  if (flameScanDir) { a += 5; if (a >= ANG_FLAME_SCAN_MAX) flameScanDir = false; }
  else { a -= 5; if (a <= ANG_FLAME_SCAN_MIN) flameScanDir = true; }
  writeServo(servoFlame, ST.angFlame, a);
}

void flameServoIdle() {
  writeServo(servoFlame, ST.angFlame, ANG_FLAME_IDLE);
}

// ================================================================================
//  ALERTES — MQTT + TELEGRAM
// ================================================================================
int alertIdx(const char* t) {
  if (!strcmp(t, "fire")) return 0;
  if (!strcmp(t, "smoke_high")) return 1;
  if (!strcmp(t, "rfid_denied")) return 2;
  if (!strcmp(t, "rain")) return 3;
  if (!strcmp(t, "battery_low")) return 4;
  if (!strcmp(t, "power_outage")) return 5;
  if (!strcmp(t, "solar_mode")) return 6;
  if (!strcmp(t, "wifi_lost")) return 7;
  if (!strcmp(t, "mqtt_lost")) return 8;
  return 9;
}

void sendAlert(const char* type, const char* severity, const char* title, const char* msg) {
  int i = alertIdx(type);
  if (millis() - tAlertCool[i] < MS_ALERT_COOL) return;
  tAlertCool[i] = millis();

  setAlertLed(true, 30000);

  StaticJsonDocument<512> doc;
  doc["type"] = type;
  doc["severity"] = severity;
  doc["title"] = title;
  doc["message"] = msg;
  doc["device"] = DEVICE_ID;
  doc["temperature"] = ST.temp;
  doc["humidity"] = ST.hum;
  doc["smoke"] = ST.smoke;
  doc["flame"] = ST.flame;
  doc["battery"] = ST.batPct;
  doc["power_mode"] = ST.pwrMode;
  doc["ip"] = ST.ip;

  char buf[512];
  serializeJson(doc, buf, sizeof(buf));
  if (mqtt.connected()) mqtt.publish(T_ALERT, buf, false);

#if USE_TELEGRAM
  if (WiFi.status() == WL_CONNECTED && strlen(TELEGRAM_TOKEN) > 10) {
    String text = "Smart Home\n";
    text += String(title) + "\n" + String(msg) + "\n";
    text += "Type: " + String(type) + " | " + String(severity) + "\n";
    text += "T:" + String(ST.temp, 1) + "C H:" + String(ST.hum, 0);
    text += "% MQ:" + String(ST.smoke);
    text += " Flamme:" + String(ST.flame ? "OUI" : "NON");
    text += "\nBat:" + String(ST.batPct, 0) + "% " + ST.pwrMode;

    HTTPClient http;
    String url = "https://api.telegram.org/bot";
    url += TELEGRAM_TOKEN;
    url += "/sendMessage";
    http.begin(url);
    http.addHeader("Content-Type", "application/json");
    StaticJsonDocument<768> tg;
    tg["chat_id"] = TELEGRAM_CHAT;
    tg["text"] = text;
    char body[768];
    serializeJson(tg, body, sizeof(body));
    http.POST(body);
    http.end();
  }
#endif
  Serial.printf("[ALERTE] %s — %s\n", title, msg);
}

// ================================================================================
//  MQTT
// ================================================================================
void publishAll() {
  if (!mqtt.connected()) return;
  if (!isnan(ST.temp)) mqtt.publish(T_TEMP, String(ST.temp, 1).c_str(), true);
  if (!isnan(ST.hum))  mqtt.publish(T_HUM, String(ST.hum, 1).c_str(), true);
  mqtt.publish(T_SMOKE, String(ST.smoke).c_str(), true);
  mqtt.publish(T_FIRE, ST.fire ? "true" : "false", true);
  mqtt.publish(T_PRES, ST.usPres ? "true" : "false", true);
  mqtt.publish(T_RAIN, ST.rain ? "true" : "false", true);
  if (ST.distance >= 0) mqtt.publish(T_DIST, String(ST.distance, 1).c_str(), true);
  mqtt.publish(T_LIGHT, ST.lightOn ? "true" : "false", true);
  mqtt.publish(T_PUMP, ST.pumpOn ? "true" : "false", true);
  mqtt.publish(T_PWR, ST.pwrMode.c_str(), true);
  mqtt.publish(T_BAT, String(ST.batPct, 0).c_str(), true);

  StaticJsonDocument<64> j;
  char b[80];
  j["position"] = ST.angClothes;
  serializeJson(j, b, sizeof(b));
  mqtt.publish(T_SERVO, b, true);

  j.clear();
  j["open"] = ST.doorOpen;
  j["angle"] = ST.angDoor;
  serializeJson(j, b, sizeof(b));
  mqtt.publish(T_DOOR, b, true);

  j.clear();
  j["voltage"] = ST.solarV;
  serializeJson(j, b, sizeof(b));
  mqtt.publish(T_SOLAR, b, true);
}

void publishStatus() {
  if (!mqtt.connected()) return;
  StaticJsonDocument<384> doc;
  doc["device"] = DEVICE_ID;
  doc["ip"] = ST.ip;
  doc["rssi"] = ST.rssi;
  doc["wifi"] = ST.wifiOk;
  doc["mqtt"] = ST.mqttOk;
  doc["uptime_sec"] = (millis() - ST.bootMs) / 1000;
  doc["servo_clothes"] = ST.angClothes;
  doc["servo_pump"] = ST.angPump;
  doc["servo_flame"] = ST.angFlame;
  doc["servo_door"] = ST.angDoor;
  char buf[384];
  serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(T_STATUS, buf, false);
}

void mqttCallback(char* topic, byte* payload, unsigned int len) {
  char msg[200];
  size_t n = min(len, (size_t)199);
  memcpy(msg, payload, n);
  msg[n] = '\0';

  StaticJsonDocument<128> doc;
  bool json = !deserializeJson(doc, msg);
  String t = String(topic);
  bool on = strstr(msg, "on") || strstr(msg, "true");

  if (t.indexOf("light") >= 0) {
    autoLight = false;
    if (json && doc.containsKey("state"))
      on = String(doc["state"].as<const char*>()).indexOf("on") >= 0;
    setRelayLight(on);
  } else if (t.indexOf("pump") >= 0 && !fireActive) {
    if (json) on = doc["state"] | on;
    setPump(on);
  } else if (t.indexOf("alarm") >= 0) {
    startBuzzer(15);
    sendAlert("alarm_manual", "warning", "Alarme manuelle", "Declenchee depuis le site.");
  } else if (t.indexOf("door") >= 0) {
    bool open = json ? (doc["open"] | on) : on;
    setDoor(open);
  } else if (t.indexOf("servo") >= 0) {
    int pos = json ? (doc["position"] | 90) : 90;
    writeServo(servoClothes, ST.angClothes, pos);
  }
  publishAll();
}

void mqttConnect() {
  static unsigned long last = 0;
  if (mqtt.connected() || millis() - last < 4000) return;
  last = millis();
  bool ok = strlen(MQTT_USER) > 0
    ? mqtt.connect(DEVICE_ID, MQTT_USER, MQTT_PASS)
    : mqtt.connect(DEVICE_ID);
  if (ok) {
    mqtt.subscribe(T_CMD);
    ST.mqttOk = true;
    publishAll();
  } else {
    ST.mqttOk = false;
  }
}

void wifiConnect() {
  if (WiFi.status() == WL_CONNECTED) {
    ST.wifiOk = true;
    ST.ip = WiFi.localIP().toString();
    ST.rssi = WiFi.RSSI();
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(200);
  ST.wifiOk = (WiFi.status() == WL_CONNECTED);
  if (ST.wifiOk) {
    ST.ip = WiFi.localIP().toString();
    ST.rssi = WiFi.RSSI();
    Serial.println("[WiFi] IP: " + ST.ip);
  } else {
    sendAlert("wifi_lost", "warning", "WiFi perdu", "Reconnexion en cours...");
  }
}

// ================================================================================
//  RFID
// ================================================================================
bool rfidAllowed(const String& uid) {
  for (int i = 0; i < RFID_OK_COUNT; i++)
    if (uid.equalsIgnoreCase(RFID_OK[i])) return true;
  return false;
}

void rfidLoop() {
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;

  String uid;
  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) uid += "0";
    uid += String(rfid.uid.uidByte[i], HEX);
  }
  uid.toUpperCase();
  ST.rfidUid = uid;
  bool ok = rfidAllowed(uid);

  StaticJsonDocument<200> doc;
  doc["uid"] = uid;
  doc["granted"] = ok;
  doc["card_uid"] = uid;
  if (!ok) doc["reason"] = "Carte non autorisee";
  char buf[200];
  serializeJson(doc, buf, sizeof(buf));
  if (mqtt.connected()) mqtt.publish(T_RFID, buf);

  if (ok) {
    setDoor(true);
    sendAlert("rfid_ok", "info", "Acces autorise", ("Carte: " + uid).c_str());
  } else {
    setDoor(false);
    startBuzzer(6);
    sendAlert("rfid_denied", "warning", "Acces refuse", ("Carte inconnue: " + uid).c_str());
  }
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}

// ================================================================================
//  INCENDIE
// ================================================================================
void fireLoop() {
  ST.flame = (digitalRead(PIN_FLAME) == LOW);
  bool smokeFire = ST.smoke >= MQ2_FIRE;
  bool smokeHigh = ST.smoke >= MQ2_ALARM;
  ST.fire = ST.flame || smokeFire;

  if (smokeHigh || ST.flame) flameServoScan();
  else flameServoIdle();

  if (ST.fire && !fireActive) {
    fireActive = true;
    setPump(true);
    startBuzzer(25);
    setAlertLed(true);
    sendAlert("fire", "critical", "INCENDIE DETECTE",
      "Flamme ou fumee critique — pompe activee, alarme sonore.");
  }
  if (!ST.fire) {
    fireActive = false;
    if (buzzPulses <= 0 && !ST.rain) setAlertLed(false);
  }

  if (ST.smoke >= MQ2_WARN && !ST.fire) {
    sendAlert("smoke_high", "warning", "Fumee elevee",
      "Surveillance renforcee — capteur flamme en balayage.");
  }

  if (ST.pumpOn && tPumpStart && (millis() - tPumpStart > MS_PUMP_MAX))
    setPump(false);
}

// ================================================================================
//  LCD
// ================================================================================
void lcdPad16(char* L) {
  int len = strlen(L);
  for (int i = len; i < LCD_COLS; i++) L[i] = ' ';
  L[LCD_COLS] = '\0';
}

void lcdShow() {
  char L[17];
  lcd.setCursor(0, 0);
  snprintf(L, sizeof(L), "T:%.1f H:%.0f",
    isnan(ST.temp) ? 0.0f : ST.temp, isnan(ST.hum) ? 0.0f : ST.hum);
  lcdPad16(L);
  lcd.print(L);

  lcd.setCursor(0, 1);
  snprintf(L, sizeof(L), "MQ:%d %c%c Wi%s",
    ST.smoke,
    ST.fire ? 'F' : '-',
    ST.rain ? 'P' : '-',
    ST.wifiOk ? '+' : 'x');
  lcdPad16(L);
  lcd.print(L);
}

// ================================================================================
//  SETUP
// ================================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Smart Home ESP32 — PFE ===");

  ST.bootMs = millis();

  pinMode(PIN_MQ2, INPUT);
  pinMode(PIN_FLAME, INPUT);
  pinMode(PIN_RAIN, INPUT_PULLUP);
  pinMode(PIN_MAINS, INPUT);
  pinMode(PIN_US_TRIG, OUTPUT);
  pinMode(PIN_US_ECHO, INPUT);
  pinMode(PIN_RELAY_LIGHT, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  digitalWrite(PIN_RELAY_LIGHT, HIGH);
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_LED_RED, LOW);

  servoClothes.setPeriodHertz(50);
  servoPump.setPeriodHertz(50);
  servoFlame.setPeriodHertz(50);
  servoDoor.setPeriodHertz(50);
  servoClothes.attach(PIN_SERVO_CLOTHES);
  servoPump.attach(PIN_SERVO_PUMP);
  servoFlame.attach(PIN_SERVO_FLAME);
  servoDoor.attach(PIN_SERVO_DOOR);
  setClothesOut();
  setPump(false);
  flameServoIdle();
  setDoor(false);

  dht.begin();
  SPI.begin(18, 19, 23, PIN_RFID_SS);
  rfid.PCD_Init();

  Wire.begin(PIN_LCD_SDA, PIN_LCD_SCL);
  lcd.init();
  lcd.backlight();
  lcd.print("Smart Home IoT");
  lcd.setCursor(0, 1);
  lcd.print("Demarrage...");

  wifiConnect();
  mqtt.setClient(wifiClient);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(1024);
  mqttConnect();

  Serial.println("[OK] Systeme pret.");
}

// ================================================================================
//  LOOP
// ================================================================================
void loop() {
  unsigned long now = millis();

  if (now - tWifi > 8000) { tWifi = now; wifiConnect(); }
  mqttConnect();
  if (mqtt.connected()) mqtt.loop();
  else ST.mqttOk = false;

  if (tAlertLedOff && now >= tAlertLedOff) setAlertLed(false);

  buzzerTick();
  rfidLoop();

  if (tDoorClose && now >= tDoorClose) {
    setDoor(false);
    tDoorClose = 0;
  }

  if (now - tSmoke > MS_SMOKE) {
    tSmoke = now;
    ST.smoke = analogRead(PIN_MQ2);
    fireLoop();
  }

  if (now - tSens > MS_SENSORS) {
    tSens = now;

    float cm = readUltrasonCm();
    ST.distance = cm;
    ST.usPres = (cm >= US_DIST_MIN && cm <= US_DIST_MAX);
    if (ST.usPres) lastMotion = now;

    static bool rLast = false;
    static unsigned long rCh = 0;
    bool rRaw = digitalRead(PIN_RAIN) == LOW;
    if (rRaw != rLast) { rCh = now; rLast = rRaw; }
    if (now - rCh > MS_RAIN_DEB) ST.rain = rRaw;

    if (ST.rain && !rainDone) {
      rainDone = true;
      setClothesIn();
      startBuzzer(10);
      sendAlert("rain", "warning", "Pluie detectee", "Vetements rentres automatiquement.");
    }
    if (!ST.rain) rainDone = false;

    if (autoLight) {
      if (ST.usPres) {
        setRelayLight(true);
        lastMotion = now;
      } else if (ST.lightOn && lastMotion && (now - lastMotion > MS_LIGHT_OFF)) {
        setRelayLight(false);
      }
    }

    ST.batV = readVoltage(PIN_BAT_ADC);
    ST.solarV = readVoltage(PIN_SOLAR_ADC);
    ST.mains = (digitalRead(PIN_MAINS) == HIGH);
    ST.batPct = constrain((ST.batV - BAT_V_MIN) / (BAT_V_MAX - BAT_V_MIN) * 100.f, 0.f, 100.f);

    String prev = ST.pwrMode;
    if (ST.mains) ST.pwrMode = "mains";
    else if (ST.solarV > 2.0f) ST.pwrMode = "solar";
    else ST.pwrMode = "battery_only";

    if (!ST.mains && prev == "mains")
      sendAlert("power_outage", "critical", "Coupure secteur", "Mode batterie/solaire.");
    if (ST.pwrMode == "solar" && prev != "solar" && !ST.mains)
      sendAlert("solar_mode", "info", "Mode solaire", "Alimentation panneau solaire.");

    if (ST.batPct <= BAT_CRIT_PCT)
      sendAlert("battery_low", "critical", "Batterie critique", "Charge tres basse.");
    else if (ST.batPct <= BAT_LOW_PCT)
      sendAlert("battery_low", "warning", "Batterie faible", "Recharge conseillee.");
  }

  if (now - tDht > MS_DHT) {
    tDht = now;
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) { ST.temp = t; ST.hum = h; ST.dhtOk = true; }
    else ST.dhtOk = false;
  }

  if (now - tLcd > MS_LCD) { tLcd = now; lcdShow(); }
  if (now - tPub > MS_MQTT_PUB) { tPub = now; publishAll(); }
  if (now - tStat > MS_STATUS) { tStat = now; publishStatus(); }
}
