#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <Firebase_ESP_Client.h>
#include <Wire.h>
#include "time.h"
#include "addons/TokenHelper.h"
#include "addons/RTDBHelper.h"
#include <ZMPT101B.h>
#include <Preferences.h>

// ═══════════════════════════════════════════════════════
//  CONFIGURATION FIREBASE
// ═══════════════════════════════════════════════════════
#define API_KEY       "AIzaSyBKh306xUzi8_WW29-jlwUK9lVQZw4_x78"
#define USER_EMAIL    "chebiba@gmail.com"
#define USER_PASSWORD "chebiba@gmail.com"
#define DATABASE_URL  "https://smart-hplus-irrigation-control-default-rtdb.europe-west1.firebasedatabase.app/"

// ═══════════════════════════════════════════════════════
//  PINS RELAIS  (actif LOW — carte bleue)
//  Relay1 = impulsion ON  contacteur pompe
//  Relay2 = impulsion OFF contacteur pompe
//  Relay3 = vanne RIGHT
//  Relay4 = vanne LEFT
// ═══════════════════════════════════════════════════════
#define RELAY_PUMP_ON    25
#define RELAY_PUMP_OFF   26
#define RELAY_VALVE_R    27
#define RELAY_VALVE_L    33

#define PULSE_MS        1000   // durée impulsion contacteur (ms)
#define RESET_WIFI_PIN     0   // bouton BOOT → reset WiFi



// ═══════════════════════════════════════════════════════
//  ZMPT101B — MESURE TENSION AC
// ═══════════════════════════════════════════════════════
#define VOLTAGE_PIN          34
#define FREQUENCY            50       // Hz réseau européen/africain
#define SENSITIVITY_DEFAULT  500.0f   // valeur par défaut avant calibrage

ZMPT101B voltageSensor(VOLTAGE_PIN, FREQUENCY);
Preferences preferences;


// ═══════════════════════════════════════════════════════
//  XKC-Y26 — CAPTEUR FLUX EAU
//  G = droite (RIGHT)  → pin 35
//  SP = gauche (LEFT)  → pin 32 ... 
// ═══════════════════════════════════════════════════════
#define WATER_SENSOR_RIGHT  35   // G  — droite
#define WATER_SENSOR_LEFT   32  // G - gauche


// ═══════════════════════════════════════════════════════
//  CHEMINS FIREBASE
//  /writings/ = données envoyées par l'ESP32 (capteurs)
//  /readings/ = commandes reçues depuis l'app
// ═══════════════════════════════════════════════════════
const char* PATH_TEMP      = "temperature";
const char* PATH_IP        = "ip";
const char* PATH_TIMESTAMP = "timestamp";
const char* PATH_BOOT_TIME = "systemStartTime";
const char* PATH_VOLTAGE   = "volt";
const char* PATH_TEMPERATURE_CPU = "temperatureCPU";
const char* PATH_SIGNAL_WIFI = "signalWifi";
const char* PATH_WATER_RIGHT = "waterRight";
const char* PATH_WATER_LEFT  = "waterLeft";

const char* PATH_PUMP         = "/readings/pumpMotor";
const char* PATH_VALVE        = "/readings/valveDirection";
const char* PATH_CALIBRATE    = "/readings/calibrateVoltage";

// ═══════════════════════════════════════════════════════
//  OBJETS FIREBASE
//  fbdo_write → setJSON  (écriture capteurs)
//  fbdo_read  → getString (lecture commandes)
//  Deux objets séparés pour éviter toute collision
// ═══════════════════════════════════════════════════════
FirebaseData   fbdo_write;
FirebaseData   fbdo_read;
FirebaseAuth   auth;
FirebaseConfig config;
FirebaseJson   json;

// ═══════════════════════════════════════════════════════
//  ÉTAT SYSTÈME
// ═══════════════════════════════════════════════════════
String uid;
String databasePath;

// Remplace pumpIsOn + pumpIsOff par un seul enum — plus lisible
// UNKNOWN = état inconnu au démarrage (force la première exécution)
enum PumpState { PUMP_UNKNOWN, PUMP_ON, PUMP_OFF };
PumpState pumpState = PUMP_UNKNOWN;

// Même logique pour la vanne
enum ValveState { VALVE_UNKNOWN, VALVE_RIGHT, VALVE_LEFT };
ValveState valveState = VALVE_UNKNOWN;

bool     bootTimeSent = false;
unsigned long sendDataPrevMillis = 0;
const unsigned long SEND_INTERVAL = 5000; // 5 sec

const char* NTP_SERVER = "pool.ntp.org";

// Fonction pour lire la température interne (spécifique ESP32)
#ifdef __cplusplus
extern "C" {
#endif
uint8_t temprature_sens_read();
#ifdef __cplusplus
}
#endif

// ═══════════════════════════════════════════════════════
//  FONCTIONS UTILITAIRES
// ═══════════════════════════════════════════════════════

String ipToString(IPAddress ip) {
  return String(ip[0]) + "." + String(ip[1]) + "."
       + String(ip[2]) + "." + String(ip[3]);
}

unsigned long getEpochTime() {
  time_t now;
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) return 0;
  time(&now);
  return now;
}

// Impulsion relais actif LOW :
//   LOW  pendant PULSE_MS → actionne le contacteur
//   HIGH → relâche (relais éteint, contacteur reste en position)
void pulseRelay(int pin) {
  digitalWrite(pin, HIGH);   // ← HIGH active le relais
  delay(PULSE_MS);
  digitalWrite(pin, LOW);    // ← LOW relâche
}

// ═══════════════════════════════════════════════════════
//  WIFI — WiFiManager
// ═══════════════════════════════════════════════════════
void initWiFi() {
  // Bouton BOOT maintenu au démarrage → efface le WiFi sauvegardé
  pinMode(RESET_WIFI_PIN, INPUT_PULLUP);
  if (digitalRead(RESET_WIFI_PIN) == LOW) {
    Serial.println("[WiFi] Reset credentials...");
    WiFiManager wm;
    wm.resetSettings();
    delay(1000);
    ESP.restart();
  }

  WiFiManager wm;
  wm.setConfigPortalTimeout(180); // 3 min pour configurer, sinon reboot

  // "IrrigationESP32" = nom du point d'accès si pas de WiFi connu
  if (!wm.autoConnect("IrriPlus", "12345678")) {
    Serial.println("[WiFi] Echec connexion → redémarrage");
    delay(3000);
    ESP.restart();
  }

  Serial.print("[WiFi] Connecté : ");
  Serial.println(WiFi.localIP());
}

// ═══════════════════════════════════════════════════════
//  CALIBRAGE TENSION via Firebase
//  App envoie la vraie tension dans readings/calibrateVoltage
//  ESP32 calcule la sensitivity, la sauvegarde en flash
//  Remet "done" dans Firebase pour ne pas recalibrer en boucle
// ═══════════════════════════════════════════════════════
void checkCalibration() {
  String calibPath = databasePath + PATH_CALIBRATE;
  if (!Firebase.RTDB.getString(&fbdo_read, calibPath)) return;

  String val = fbdo_read.stringData();
  if (val == "" || val == "0" || val == "done") return;

  float actualVoltage = val.toFloat();
  if (actualVoltage < 100.0f || actualVoltage > 300.0f) {
    Serial.printf("[Calibrage] Valeur invalide : %s\n", val.c_str());
    return;
  }

  float rawVoltage = voltageSensor.getRmsVoltage(20);
  if (rawVoltage < 1.0f) {
    Serial.println("[Calibrage] Pas de signal détecté");
    return;
  }

  float currentSensitivity = preferences.getFloat("sensitivity", SENSITIVITY_DEFAULT);
  float newSensitivity = currentSensitivity * (actualVoltage / rawVoltage);

  voltageSensor.setSensitivity(newSensitivity);

  preferences.begin("irrigation", false);
  preferences.putFloat("sensitivity", newSensitivity);
  preferences.end();

  Serial.printf("[Calibrage] %.1fV brut → %.1fV réel → sensitivity=%.4f\n",
                rawVoltage, actualVoltage, newSensitivity);

  Firebase.RTDB.setString(&fbdo_write, calibPath, "done");
}

// ═══════════════════════════════════════════════════════
//  FIREBASE — envoi données capteurs
// ═══════════════════════════════════════════════════════
void sendSensorData() {
  unsigned long ts = getEpochTime();

  // --- LECTURE DE LA TEMPÉRATURE INTERNE ---
  // Note : La valeur brute est en Fahrenheit sur l'ESP32
  float temp_f = temprature_sens_read();
  float temp_c = (temp_f - 32.0) / 1.8;

  Serial.print(F("Température Interne Puce : "));
  Serial.print(temp_c);
  Serial.println(F(" °C"));

  // Tension AC — 20 périodes pour stabilité
  float voltage = voltageSensor.getRmsVoltage(20);
  Serial.printf("[Tension] %.1f V\n", voltage);

   // ── Capteurs eau ──────────────────────────────────────
  bool waterRight = digitalRead(WATER_SENSOR_RIGHT);
  bool waterLeft  = digitalRead(WATER_SENSOR_LEFT);
  Serial.printf("[Eau] Droite=%s  Gauche=%s\n",
                waterRight ? "OUI" : "NON",
                waterLeft  ? "OUI" : "NON");

  json.set(PATH_TEMP,      String(random(300)));  // TODO: remplacer par vrai capteur
  json.set(PATH_IP,        ipToString(WiFi.localIP()));
  json.set(PATH_TIMESTAMP, String(ts));
  json.set(PATH_VOLTAGE,     String(voltage, 1));   // ← tension réelle ZMPT101B
  json.set(PATH_TEMPERATURE_CPU,   String(temp_c));  // TODO: remplacer par vrai capteur
  json.set(PATH_SIGNAL_WIFI,   String(WiFi.RSSI())); 
  json.set(PATH_WATER_RIGHT, waterRight ? "ON" : "OFF");  // ← eau droite
  json.set(PATH_WATER_LEFT,  waterLeft  ? "ON" : "OFF");  // ← eau gauche

  if (!bootTimeSent) {
    json.set(PATH_BOOT_TIME, String(ts));
    bootTimeSent = true;
  }

  bool ok = Firebase.RTDB.setJSON(&fbdo_write, databasePath + "/writings", &json);
  Serial.printf("[Firebase] sendSensorData : %s\n", ok ? "ok" : fbdo_write.errorReason().c_str());
}

// ═══════════════════════════════════════════════════════
//  FIREBASE — lecture commandes et contrôle relais
//
//  LOGIQUE POMPE (contacteur bistable) :
//    - Relay1 (PUMP_ON)  : impulsion → contacteur s'enclenche → moteur démarre
//    - Relay2 (PUMP_OFF) : impulsion → contacteur se désengage → moteur s'arrête
//    - pumpState évite de répéter l'impulsion si la commande n'a pas changé
//
//  LOGIQUE VANNE :
//    - Relay3 (VALVE_R) HIGH + Relay4 (VALVE_L) LOW → vanne RIGHT
//    - Relay3 LOW + Relay4 HIGH → vanne LEFT
//    - valveState évite de bouger la vanne si déjà en position
// ═══════════════════════════════════════════════════════
void readAndControlRelays() {

  // ── POMPE ────────────────────────────────────────────
  String pumpFullPath = databasePath + PATH_PUMP;

  if (Firebase.RTDB.getString(&fbdo_read, pumpFullPath)) {
    String cmd = fbdo_read.stringData();
    Serial.printf("[Pompe] commande=%s  état=%d\n", cmd.c_str(), pumpState);

    if (pumpState != PUMP_ON && (cmd == "ON" || cmd == "HIGH")) {
      pulseRelay(RELAY_PUMP_ON);          // impulsion ON → contacteur s'enclenche
      pumpState = PUMP_ON;
      Serial.println("[Pompe] → ON (impulsion Relay1)");

    } else if (pumpState != PUMP_OFF && (cmd == "OFF" || cmd == "LOW")) {
      pulseRelay(RELAY_PUMP_OFF);         // impulsion OFF → contacteur se désengage
      pumpState = PUMP_OFF;
      Serial.println("[Pompe] → OFF (impulsion Relay2)");
    }
  } else {
    Serial.printf("[Pompe] erreur lecture : %s\n", fbdo_read.errorReason().c_str());
  }

  // ── VANNE ────────────────────────────────────────────
  String valveFullPath = databasePath + PATH_VALVE;

  if (Firebase.RTDB.getString(&fbdo_read, valveFullPath)) {
    String dir = fbdo_read.stringData();
    Serial.printf("[Vanne] commande=%s  état=%d\n", dir.c_str(), valveState);

 // readAndControlRelays() — vanne actif HIGH
  if (valveState != VALVE_RIGHT && dir == "RIGHT") {
        digitalWrite(RELAY_VALVE_R, HIGH);  // ← actif HIGH
        digitalWrite(RELAY_VALVE_L, LOW);
        valveState = VALVE_RIGHT;
        Serial.println("[Vanne] → RIGHT");

  } else if (valveState != VALVE_LEFT && dir == "LEFT") {
    digitalWrite(RELAY_VALVE_R, LOW);
    digitalWrite(RELAY_VALVE_L, HIGH);  // ← actif HIGH
    valveState = VALVE_LEFT;
      Serial.println("[Vanne] → LEFT");
    }
  } else {
    Serial.printf("[Vanne] erreur lecture : %s\n", fbdo_read.errorReason().c_str());
    digitalWrite(RELAY_VALVE_R, LOW);  // ← actif HIGH
    digitalWrite(RELAY_VALVE_L, LOW);
  }
    // ── CALIBRAGE TENSION ────────────────────────────────
  checkCalibration();
}

// ═══════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);

  // Relais actif HIGH au démarrage = tous éteints
  pinMode(RELAY_PUMP_ON,  OUTPUT); digitalWrite(RELAY_PUMP_ON,  LOW);  // ← LOW = éteint
  pinMode(RELAY_PUMP_OFF, OUTPUT); digitalWrite(RELAY_PUMP_OFF, LOW);
  pinMode(RELAY_VALVE_R,  OUTPUT); digitalWrite(RELAY_VALVE_R,  LOW);
  pinMode(RELAY_VALVE_L,  OUTPUT); digitalWrite(RELAY_VALVE_L,  LOW);

// ZMPT101B
  analogSetAttenuation(ADC_11db);
  analogReadResolution(12);

// Water Detector
  pinMode(WATER_SENSOR_RIGHT, INPUT);
  pinMode(WATER_SENSOR_LEFT,  INPUT);

  // Charger sensitivity depuis flash (sauvegardée lors du calibrage)
  preferences.begin("irrigation", false);
  float savedSensitivity = preferences.getFloat("sensitivity", SENSITIVITY_DEFAULT);
  preferences.end();
  voltageSensor.setSensitivity(savedSensitivity);
  Serial.printf("[Tension] Sensitivity chargée : %.4f\n", savedSensitivity);

  initWiFi();
  configTime(0, 0, NTP_SERVER);

  config.api_key                  = API_KEY;
  auth.user.email                 = USER_EMAIL;
  auth.user.password              = USER_PASSWORD;
  config.database_url             = DATABASE_URL;
  config.token_status_callback    = tokenStatusCallback;
  config.max_token_generation_retry = 5;

  Firebase.reconnectWiFi(true);
  fbdo_write.setResponseSize(4096);
  fbdo_read.setResponseSize(4096);

  Firebase.begin(&config, &auth);

  Serial.println("[Firebase] Attente UID...");
  while (auth.token.uid == "") {
    Serial.print('.');
    delay(1000);
  }
  uid          = auth.token.uid.c_str();
  databasePath = "/UsersData/" + uid;
  Serial.printf("[Firebase] UID : %s\n", uid.c_str());
}


// ═══════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════
void loop() {
  if (!Firebase.ready()) return;
  

  // Envoi capteurs toutes les SEND_INTERVAL ms
  if (millis() - sendDataPrevMillis >= SEND_INTERVAL || sendDataPrevMillis == 0) {
    sendDataPrevMillis = millis();
    sendSensorData();
  }

  // Lecture commandes et contrôle relais à chaque cycle
  readAndControlRelays();

  delay(5000);
}
