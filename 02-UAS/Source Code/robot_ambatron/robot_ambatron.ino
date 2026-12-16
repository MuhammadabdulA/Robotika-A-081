//*****************************************************************
// ROBOT AMBATRON - Robot Bela Negara BNU 4.0 Generasi II
// Firmware ESP32 untuk robot deteksi & penghindar objek (YOLO11n)
//
// Nama : Muhammad Abdul Aziz
// NPM  : 23081010209
//
// Protokol serial (115200 baud, 1 karakter per perintah):
//   '1' Maju           '2' Belok kiri      '3' Belok kanan
//   '4' Mundur         '5' Berhenti lalu belok kiri
//   '0' Berhenti
//   '?' Identitas -> balas "AMBATRON <versi>" (dipakai auto-detect port)
//   'W' Watchdog ON  (robot berhenti sendiri jika > 1 detik tanpa perintah)
//   'w' Watchdog OFF (default, agar kontrol manual tetap jalan terus)
//   'L' / 'M' / 'H'  Kecepatan rendah / sedang / tinggi
//
// Kompatibel dengan protokol robot versi YOLOv8 sebelumnya ('0'..'5'),
// jadi skrip Python lama tetap bisa dipakai.
// Mendukung ESP32 Arduino core 2.x (ledcSetup) dan 3.x (ledcAttach).
//*****************************************************************

#include <Arduino.h>

#define FW_ID      "AMBATRON"
#define FW_VERSION "1.0"

// ---------------- Pin (sama dengan rangkaian BNU Gen 2) ----------------
// Motor Kiri
const int motor1Pin1 = 22;
const int motor1Pin2 = 23;
const int enable1Pin = 21;

// Motor Kanan
const int motor2Pin1 = 17;
const int motor2Pin2 = 18;
const int enable2Pin = 16;

// ---------------- PWM ----------------
const int PWM_FREQ  = 30000;
const int PWM_RES   = 8;      // 0..255
const int PWM_CH_L  = 0;      // kanal motor kiri  (core 2.x)
const int PWM_CH_R  = 1;      // kanal motor kanan (core 2.x)

// Kecepatan (duty cycle). Belok sedikit lebih pelan agar tidak "selip".
int speedDrive = 215;
int speedTurn  = 190;

// ---------------- Watchdog ----------------
bool watchdogOn = false;
const unsigned long WATCHDOG_MS = 1000;
unsigned long lastCmdMs = 0;

char currentCmd = '0';

// =====================================================================
// PWM helper: API berbeda antara ESP32 core 2.x dan 3.x
// =====================================================================
void pwmSetup() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(enable1Pin, PWM_FREQ, PWM_RES);
  ledcAttach(enable2Pin, PWM_FREQ, PWM_RES);
#else
  ledcSetup(PWM_CH_L, PWM_FREQ, PWM_RES);
  ledcSetup(PWM_CH_R, PWM_FREQ, PWM_RES);
  ledcAttachPin(enable1Pin, PWM_CH_L);
  ledcAttachPin(enable2Pin, PWM_CH_R);
#endif
}

void pwmWrite(int dutyLeft, int dutyRight) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(enable1Pin, dutyLeft);
  ledcWrite(enable2Pin, dutyRight);
#else
  ledcWrite(PWM_CH_L, dutyLeft);
  ledcWrite(PWM_CH_R, dutyRight);
#endif
}

// dir: +1 maju, -1 mundur, 0 berhenti
void setMotorDir(int pinA, int pinB, int dir) {
  if (dir > 0)      { digitalWrite(pinA, HIGH); digitalWrite(pinB, LOW);  }
  else if (dir < 0) { digitalWrite(pinA, LOW);  digitalWrite(pinB, HIGH); }
  else              { digitalWrite(pinA, LOW);  digitalWrite(pinB, LOW);  }
}

void drive(int dirLeft, int dirRight, int duty) {
  setMotorDir(motor1Pin1, motor1Pin2, dirLeft);
  setMotorDir(motor2Pin1, motor2Pin2, dirRight);
  pwmWrite(dirLeft  != 0 ? duty : 0,
           dirRight != 0 ? duty : 0);
}

void robotMaju()      { drive(+1, +1, speedDrive); }
void robotMundur()    { drive(-1, -1, speedDrive); }
void robotKiri()      { drive(-1, +1, speedTurn);  }  // putar di tempat ke kiri
void robotKanan()     { drive(+1, -1, speedTurn);  }  // putar di tempat ke kanan
void robotBerhenti()  { drive(0, 0, 0); }

// =====================================================================
// Eksekusi perintah
// =====================================================================
void handleCommand(char c) {
  // Abaikan karakter enter/spasi dari Serial Monitor
  if (c == '\r' || c == '\n' || c == ' ') return;

  // ---- Perintah non-gerak ----
  if (c == '?') { Serial.println(F(FW_ID " " FW_VERSION)); return; }
  if (c == 'W') { watchdogOn = true;  lastCmdMs = millis(); Serial.println(F("Watchdog ON"));  return; }
  if (c == 'w') { watchdogOn = false; Serial.println(F("Watchdog OFF")); return; }
  if (c == 'L') { speedDrive = 170; speedTurn = 160; Serial.println(F("Kecepatan RENDAH")); return; }
  if (c == 'M') { speedDrive = 215; speedTurn = 190; Serial.println(F("Kecepatan SEDANG")); return; }
  if (c == 'H') { speedDrive = 255; speedTurn = 220; Serial.println(F("Kecepatan TINGGI")); return; }

  // ---- Perintah gerak ----
  bool berubah = (c != currentCmd);
  lastCmdMs = millis();   // perintah gerak yang sama = heartbeat

  switch (c) {
    case '1':
      robotMaju();
      if (berubah) Serial.println(F("Robot Maju !!!"));
      break;
    case '2':
      robotKiri();
      if (berubah) Serial.println(F("Robot Belok Kiri !!!"));
      break;
    case '3':
      robotKanan();
      if (berubah) Serial.println(F("Robot Belok Kanan !!!"));
      break;
    case '4':
      robotMundur();
      if (berubah) Serial.println(F("Robot Mundur !!!"));
      break;
    case '5':
      if (berubah) Serial.println(F("Robot Berhenti lalu Belok Kiri !!!"));
      robotBerhenti();
      delay(200);
      robotKiri();
      break;
    case '0':
      robotBerhenti();
      if (berubah) Serial.println(F("Robot Berhenti !!!"));
      break;
    default:
      return;   // karakter tidak dikenal: abaikan, jangan ubah state
  }
  currentCmd = c;
}

// =====================================================================
void setup() {
  Serial.begin(115200);

  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(enable1Pin, OUTPUT);
  pinMode(motor2Pin1, OUTPUT);
  pinMode(motor2Pin2, OUTPUT);
  pinMode(enable2Pin, OUTPUT);

  pwmSetup();
  robotBerhenti();

  delay(100);
  Serial.println();
  Serial.println(F(FW_ID " " FW_VERSION " siap"));
}

void loop() {
  while (Serial.available() > 0) {
    handleCommand((char)Serial.read());
  }

  // Failsafe: jika laptop/Python macet, robot berhenti sendiri
  if (watchdogOn && currentCmd != '0' && (millis() - lastCmdMs > WATCHDOG_MS)) {
    robotBerhenti();
    currentCmd = '0';
    Serial.println(F("WATCHDOG: tidak ada perintah, robot berhenti"));
  }
}
