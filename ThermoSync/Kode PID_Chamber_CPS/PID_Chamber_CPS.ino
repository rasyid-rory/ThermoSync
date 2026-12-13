#include <Wire.h>
#include <Adafruit_SHT31.h>
#include <DHT.h>
#include <PID_v1.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

// =========================================================================
// 1. KONFIGURASI WI-FI & BROKER MQTT PUBLIK
// =========================================================================
const char* WIFI_SSID     = "NAMA_WIFI_ANDA";
const char* WIFI_PASSWORD = "PASSWORD_WIFI_ANDA";

const char* MQTT_BROKER   = "broker.emqx.io";
const uint16_t MQTT_PORT  = 1883;

// Ubah prefix ini jika perlu, pastikan SAMA PERSIS dengan kolom "Topic Prefix" di Web Dashboard
const char* TOPIC_TELEMETRY = "cps/chamber/lab_01/telemetry";
const char* TOPIC_CMD       = "cps/chamber/lab_01/cmd";

// =========================================================================
// 2. KONFIGURASI PIN ESP32 (Sesuai Skematik PCB CPS)
// =========================================================================
// Sensor SHT31 (I2C)
const uint8_t PIN_SDA = 21;   // D21 (GPIO 21) -> SHT_Data (pull-up R1 10K)
const uint8_t PIN_SCL = 22;   // D22 (GPIO 22) -> SHT_SCK

// Sensor DHT11
const uint8_t PIN_DHT = 4;    // D4 (GPIO 4)   -> DHT_Data

// Driver Motor L298N - Channel A: Fan DC 12V Chamber (OUT1 +, OUT2 -)
const uint8_t PIN_ENA = 25;   // D25 (GPIO 25) -> L298_ENA (PWM Kipas)
const uint8_t PIN_IN1 = 26;   // D26 (GPIO 26) -> L298_IN1
const uint8_t PIN_IN2 = 27;   // D27 (GPIO 27) -> L298_IN2

// Driver Motor L298N - Channel B: Pemanas PTC (OUT3 +, OUT4 -)
const uint8_t PIN_ENB = 33;   // D33 (GPIO 33) -> L298_ENB (PWM Pemanas PTC)
const uint8_t PIN_IN3 = 14;   // D14 (GPIO 14) -> L298_IN3
const uint8_t PIN_IN4 = 13;   // D13 (GPIO 13) -> L298_IN4

// =========================================================================
// 3. PARAMETER KONTROL PID, SENSOR, DAN MODULASI PWM (PTC & KIPAS)
// =========================================================================
double pidSetpoint = 35.0;    // Target suhu chamber (°C)
double pidInput    = 0.0;     // Suhu umpan balik terfilter untuk PID (°C)
double pidOutput   = 0.0;     // Output PID (-100.0% = Dingin Penuh, +100.0% = Panas Penuh)

// Parameter tuning PID Split-Range
double kp = 14.0;
double ki = 0.25;
double kd = 4.0;

// Pengaturan PWM Pemanas PTC (Channel B)
const uint8_t PWM_PTC_MIN   = 25;     // PWM minimum saat pemanas mulai aktif
int pwmPtcMax               = 255;    // Batas maksimum PWM PTC (ubah via MAXPTC=0..255)
const float SUHU_MAX_SAFETY = 65.0f;  // Cut-off darurat pemanas jika suhu chamber >= 65 °C

// Pengaturan PWM & Ramping Fan DC 12V (Channel A)
int pwmKipasMin                      = 75;   // Batas bawah putaran kipas stabil (ubah via MINFAN=)
const uint8_t PWM_KIPAS_MAX          = 255;  // PWM maksimum kipas
const uint8_t PWM_FAILSAFE           = 0;    // PWM saat semua sensor gagal dibaca
const double  PID_DEADBAND_PCT       = 3.0;  // Zona netral (-3% .. +3%) agar PTC & kipas tidak bentrok
const double  HYSTERESIS_BAWAH       = 0.15; // Toleransi di bawah setpoint sebelum kipas mati (°C)
const unsigned long KICKSTART_MS     = 250;  // Durasi start awal kipas di MAX (255)
const unsigned long INTERVAL_RAMP_MS = 250;  // Interval langkah perubahan PWM kipas (250 ms)
int pwmRampTurunStep                 = 8;    // Turun maks 8 PWM per 250 ms (~32 PWM/detik)
const int PWM_RAMP_NAIK_STEP         = 15;   // Naik maks 15 PWM per 250 ms (~60 PWM/detik)

// Interval pembacaan dan komunikasi
const unsigned long INTERVAL_PID_MS       = 500;   // Interval baca SHT31, update PID, & kirim MQTT (500 ms)
const unsigned long INTERVAL_DHT_MS       = 2500;  // Interval baca DHT11 (>= 2 detik)
const unsigned long INTERVAL_RECONNECT_MS = 5000;  // Interval coba ulang Wi-Fi/MQTT (5 detik, non-blocking)
const double FILTER_ALPHA                 = 0.5;   // Faktor low-pass EMA suhu

// false = Prioritas SHT31 (DHT11 otomatis jadi cadangan jika SHT31 putus)
// true  = Rata-rata SHT31 & DHT11 jika keduanya terbaca valid
const bool GUNAKAN_RATA_RATA_SENSOR = false;

// =========================================================================
// 4. OBJEK & VARIABEL GLOBAL
// =========================================================================
Adafruit_SHT31 sht31 = Adafruit_SHT31();
DHT dht(PIN_DHT, DHT11);
PID pid(&pidInput, &pidOutput, &pidSetpoint, kp, ki, kd, P_ON_E, DIRECT);

WiFiClient espClient;
PubSubClient mqttClient(espClient);

bool sht31Aktif            = false;
uint8_t alamatSHT31        = 0x44;
bool sensorTerinisialisasi = false;
bool modeAuto              = true;
bool modePlotter           = true;  // true = format Serial Plotter, false = log teks lengkap
int pwmFanManual           = 0;
int pwmPtcManual           = 0;

float suhuSHTTerakhir      = NAN;
float lembapSHTTerakhir    = NAN;
float suhuDHTTerakhir      = NAN;
float lembapDHTTerakhir    = NAN;
const char* sumberSensor   = "NONE";

int targetPwmPtc           = 0;
int pwmPtcAktif            = 0;

int targetPwmFan           = 0;
int pwmFanAktif            = 0;
bool kipasSedangBerputar   = false;
bool sedangKickstart       = false;
unsigned long waktuMulaiKickstart = 0;
unsigned long waktuRampTerakhir   = 0;

unsigned long waktuPidTerakhir       = 0;
unsigned long waktuDhtTerakhir       = 0;
unsigned long waktuReconnectTerakhir = 0;

char cmdBuf[64];
uint8_t cmdIdx = 0;

// Deklarasi awal fungsi
void prosesPerintah(char* cmd);
void kirimTelemetriMqtt();

// =========================================================================
// 5. FUNGSI WI-FI & MQTT
// =========================================================================
void formatAngkaJson(char* buf, size_t len, float nilai, uint8_t desimal) {
  if (isnan(nilai) || isinf(nilai)) {
    snprintf(buf, len, "null");
  } else {
    snprintf(buf, len, "%.*f", desimal, nilai);
  }
}

void kirimTelemetriMqtt() {
  if (!mqttClient.connected()) return;

  char strSp[16], strTemp[16], strShtT[16], strShtH[16], strDhtT[16], strDhtH[16];
  formatAngkaJson(strSp,   sizeof(strSp),   (float)pidSetpoint, 2);
  formatAngkaJson(strTemp, sizeof(strTemp), sensorTerinisialisasi ? (float)pidInput : NAN, 2);
  formatAngkaJson(strShtT, sizeof(strShtT), suhuSHTTerakhir, 2);
  formatAngkaJson(strShtH, sizeof(strShtH), lembapSHTTerakhir, 1);
  formatAngkaJson(strDhtT, sizeof(strDhtT), suhuDHTTerakhir, 1);
  formatAngkaJson(strDhtH, sizeof(strDhtH), lembapDHTTerakhir, 0);

  char payload[384];
  snprintf(
    payload, sizeof(payload),
    "{\"sp\":%s,\"temp\":%s,\"sht_t\":%s,\"sht_h\":%s,\"dht_t\":%s,\"dht_h\":%s,"
    "\"src\":\"%s\",\"pid\":%.1f,\"ptc\":%d,\"fan\":%d,\"mode\":\"%s\","
    "\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f,\"max_ptc\":%d,\"min_fan\":%d}",
    strSp, strTemp, strShtT, strShtH, strDhtT, strDhtH,
    sumberSensor, pidOutput, pwmPtcAktif, pwmFanAktif,
    modeAuto ? "AUTO" : "MANUAL",
    kp, ki, kd, pwmPtcMax, pwmKipasMin
  );

  mqttClient.publish(TOPIC_TELEMETRY, payload);
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char msg[128];
  unsigned int copyLen = (length < sizeof(msg) - 1) ? length : (sizeof(msg) - 1);
  memcpy(msg, payload, copyLen);
  msg[copyLen] = '\0';

  // Jika web mengirim format JSON seperti {"cmd":"SP=35.0"}, ekstrak isi perintahnya
  char* pCmd = strstr(msg, "\"cmd\"");
  if (pCmd != nullptr) {
    char* colon = strchr(pCmd, ':');
    char* q1 = colon ? strchr(colon, '"') : nullptr;
    char* q2 = q1 ? strchr(q1 + 1, '"') : nullptr;
    if (q1 && q2) {
      *q2 = '\0';
      prosesPerintah(q1 + 1);
      kirimTelemetriMqtt();
      return;
    }
  }

  // Format teks langsung: SP=35.0, MODE=AUTO, PTC=180, FAN=150, PID=14,0.25,4, dll.
  prosesPerintah(msg);
  kirimTelemetriMqtt();
}

void jagaKoneksiMqtt(unsigned long sekarang) {
  if (WiFi.status() != WL_CONNECTED) {
    if (sekarang - waktuReconnectTerakhir >= INTERVAL_RECONNECT_MS) {
      waktuReconnectTerakhir = sekarang;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
    return;
  }

  if (!mqttClient.connected()) {
    if (sekarang - waktuReconnectTerakhir >= INTERVAL_RECONNECT_MS) {
      waktuReconnectTerakhir = sekarang;
      char clientId[32];
      snprintf(clientId, sizeof(clientId), "esp32-cps-%04X", (uint16_t)(esp_random() & 0xFFFF));

      if (mqttClient.connect(clientId)) {
        mqttClient.subscribe(TOPIC_CMD);
        kirimTelemetriMqtt();
        if (!modePlotter) {
          Serial.println("[MQTT] Terhubung ke broker publik & subscribe topik perintah.");
        }
      }
    }
  } else {
    mqttClient.loop();
  }
}

// =========================================================================
// 6. FUNGSI SENSOR & AKTUATOR
// =========================================================================
bool hubungkanSHT31() {
  if (sht31.begin(0x44)) {
    alamatSHT31 = 0x44;
    return true;
  }
  if (sht31.begin(0x45)) {
    alamatSHT31 = 0x45;
    return true;
  }
  return false;
}

bool validasiSuhu(float t) {
  return !isnan(t) && t > -10.0f && t < 85.0f;
}

void bacaSHT31() {
  if (!sht31Aktif) {
    sht31Aktif = hubungkanSHT31();
  }

  if (!sht31Aktif) {
    suhuSHTTerakhir = NAN;
    lembapSHTTerakhir = NAN;
    return;
  }

  float t = NAN;
  float h = NAN;
  if (sht31.readBoth(&t, &h) && validasiSuhu(t)) {
    suhuSHTTerakhir = t;
    lembapSHTTerakhir = h;
  } else {
    suhuSHTTerakhir = NAN;
    lembapSHTTerakhir = NAN;
    sht31Aktif = false;
  }
}

void bacaDHT11() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (validasiSuhu(t) && t > 0.0f && !isnan(h)) {
    suhuDHTTerakhir = t;
    lembapDHTTerakhir = h;
  } else {
    suhuDHTTerakhir = NAN;
    lembapDHTTerakhir = NAN;
  }
}

float pilihSuhuAcuan() {
  bool shtOk = validasiSuhu(suhuSHTTerakhir);
  bool dhtOk = validasiSuhu(suhuDHTTerakhir);

  if (GUNAKAN_RATA_RATA_SENSOR && shtOk && dhtOk) {
    sumberSensor = "AVG";
    return (suhuSHTTerakhir + suhuDHTTerakhir) * 0.5f;
  }
  if (shtOk) {
    sumberSensor = "SHT31";
    return suhuSHTTerakhir;
  }
  if (dhtOk) {
    sumberSensor = "DHT11";
    return suhuDHTTerakhir;
  }

  sumberSensor = "NONE";
  return NAN;
}

int hitungTargetPWMPtc(double pidOutPct, double suhuSekarang) {
  if (suhuSekarang >= SUHU_MAX_SAFETY || pidOutPct < PID_DEADBAND_PCT) {
    return 0;
  }

  double norm = (pidOutPct - PID_DEADBAND_PCT) / (100.0 - PID_DEADBAND_PCT);
  if (norm < 0.0) norm = 0.0;
  if (norm > 1.0) norm = 1.0;

  int batasAtas = constrain(pwmPtcMax, 0, 255);
  if (batasAtas <= 0) return 0;

  int batasBawah = min((int)PWM_PTC_MIN, batasAtas);
  int pwm = (int)(batasBawah + norm * (batasAtas - batasBawah) + 0.5);
  return constrain(pwm, batasBawah, batasAtas);
}

int hitungTargetPWMFan(double pidOutPct, double suhuSekarang) {
  if (suhuSekarang >= SUHU_MAX_SAFETY) {
    return PWM_KIPAS_MAX;
  }

  if (pidOutPct > PID_DEADBAND_PCT) {
    return 0;
  }

  double dayaDinginPct = -pidOutPct;
  if (dayaDinginPct < PID_DEADBAND_PCT) {
    if (kipasSedangBerputar && suhuSekarang > (pidSetpoint - HYSTERESIS_BAWAH)) {
      return pwmKipasMin;
    }
    return 0;
  }

  double norm = (dayaDinginPct - PID_DEADBAND_PCT) / (100.0 - PID_DEADBAND_PCT);
  if (norm < 0.0) norm = 0.0;
  if (norm > 1.0) norm = 1.0;

  int pwm = (int)(pwmKipasMin + norm * (PWM_KIPAS_MAX - pwmKipasMin) + 0.5);
  return constrain(pwm, pwmKipasMin, PWM_KIPAS_MAX);
}

void terapkanPWMPtc(int pwmTujuan) {
  pwmTujuan = constrain(pwmTujuan, 0, pwmPtcMax);
  if (pwmTujuan != pwmPtcAktif) {
    pwmPtcAktif = pwmTujuan;
    analogWrite(PIN_ENB, pwmPtcAktif);
  }
}

void terapkanPWMKipas(int pwmTujuan, unsigned long sekarang) {
  if (!kipasSedangBerputar) {
    if (pwmTujuan <= 0) {
      return;
    }
    kipasSedangBerputar = true;
    sedangKickstart = true;
    waktuMulaiKickstart = sekarang;
    waktuRampTerakhir = sekarang;
    pwmFanAktif = PWM_KIPAS_MAX;
    analogWrite(PIN_ENA, pwmFanAktif);
    return;
  }

  if (sedangKickstart) {
    if (pwmTujuan <= 0) {
      kipasSedangBerputar = false;
      sedangKickstart = false;
      pwmFanAktif = 0;
      analogWrite(PIN_ENA, 0);
      return;
    }
    if (sekarang - waktuMulaiKickstart >= KICKSTART_MS) {
      sedangKickstart = false;
      waktuRampTerakhir = sekarang;
    }
    return;
  }

  if (sekarang - waktuRampTerakhir < INTERVAL_RAMP_MS) {
    return;
  }
  waktuRampTerakhir = sekarang;

  if (pwmTujuan <= 0) {
    if (pwmFanAktif > pwmKipasMin) {
      pwmFanAktif -= pwmRampTurunStep;
      if (pwmFanAktif < pwmKipasMin) {
        pwmFanAktif = pwmKipasMin;
      }
      analogWrite(PIN_ENA, pwmFanAktif);
    } else {
      pwmFanAktif = 0;
      kipasSedangBerputar = false;
      analogWrite(PIN_ENA, 0);
    }
    return;
  }

  if (pwmTujuan > pwmFanAktif) {
    pwmFanAktif += PWM_RAMP_NAIK_STEP;
    if (pwmFanAktif > pwmTujuan) {
      pwmFanAktif = pwmTujuan;
    }
    analogWrite(PIN_ENA, pwmFanAktif);
  } else if (pwmTujuan < pwmFanAktif) {
    pwmFanAktif -= pwmRampTurunStep;
    if (pwmFanAktif < pwmTujuan) {
      pwmFanAktif = pwmTujuan;
    }
    analogWrite(PIN_ENA, pwmFanAktif);
  }
}

// =========================================================================
// 7. ANTARMUKA PERINTAH (SERIAL & MQTT)
// =========================================================================
void cetakBantuanSerial() {
  Serial.println("\n=== PERINTAH KONTROL CHAMBER (SERIAL & MQTT) ===");
  Serial.println("  SP=35.0        -> Ubah setpoint suhu chamber (°C, rentang 28-32");
  Serial.println("  KP=14.0        -> Ubah Kp");
  Serial.println("  KI=0.25        -> Ubah Ki");
  Serial.println("  KD=4.0         -> Ubah Kd");
  Serial.println("  PID=14,0.25,4  -> Ubah Kp, Ki, Kd sekaligus");
  Serial.println("  MAXPTC=255     -> Batas maksimum PWM pemanas PTC (0-255)");
  Serial.println("  MINFAN=75      -> Batas minimum PWM kipas pendingin (0-240)");
  Serial.println("  RAMP=8         -> Langkah turun PWM kipas per 250ms (1-50)");
  Serial.println("  PLOT=1         -> Mode output Serial Plotter (grafik)");
  Serial.println("  PLOT=0         -> Mode output Serial Monitor (teks detail)");
  Serial.println("  MODE=AUTO      -> Aktifkan kontrol PID otomatis");
  Serial.println("  MODE=MAN       -> Aktifkan mode PWM manual");
  Serial.println("  PTC=180        -> Set PWM pemanas PTC (0-255, khusus MODE=MAN)");
  Serial.println("  FAN=150        -> Set PWM kipas (0-255, khusus MODE=MAN)");
  Serial.println("  STATUS         -> Tampilkan konfigurasi & status Wi-Fi/MQTT");
  Serial.println("================================================\n");
}

void cetakStatusKonfigurasi() {
  Serial.print("[CONFIG] Mode: ");
  Serial.print(modeAuto ? "AUTO" : "MANUAL");
  Serial.print(" | WiFi: ");
  Serial.print(WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "DISCONNECTED");
  Serial.print(" | MQTT: ");
  Serial.print(mqttClient.connected() ? "CONNECTED" : "DISCONNECTED");
  Serial.print(" | SP: ");
  Serial.print(pidSetpoint, 2);
  Serial.print(" C | Kp: ");
  Serial.print(kp, 3);
  Serial.print(" | Ki: ");
  Serial.print(ki, 3);
  Serial.print(" | Kd: ");
  Serial.print(kd, 3);
  Serial.print(" | MaxPTC: ");
  Serial.print(pwmPtcMax);
  Serial.print(" | MinFan: ");
  Serial.print(pwmKipasMin);
  Serial.print(" | PTC: ");
  Serial.print(pwmPtcAktif);
  Serial.print(" | Fan: ");
  Serial.println(pwmFanAktif);
}

void prosesPerintah(char* cmd) {
  while (*cmd == ' ' || *cmd == '\t') cmd++;
  size_t len = strlen(cmd);
  while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\t' || cmd[len - 1] == '\r' || cmd[len - 1] == '\n')) {
    cmd[--len] = '\0';
  }
  if (len == 0) return;

  if (strcasecmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
    cetakBantuanSerial();
  } else if (strcasecmp(cmd, "STATUS") == 0) {
    cetakStatusKonfigurasi();
  } else if (strncasecmp(cmd, "SP=", 3) == 0) {
    double val = atof(cmd + 3);
    if (val >= 10.0 && val <= 60.0) {
      pidSetpoint = val;
      if (!modePlotter) {
        Serial.print("[OK] Setpoint diubah ke ");
        Serial.print(pidSetpoint, 2);
        Serial.println(" °C");
      }
    }
  } else if (strncasecmp(cmd, "KP=", 3) == 0) {
    double val = atof(cmd + 3);
    if (val >= 0.0) {
      kp = val;
      pid.SetTunings(kp, ki, kd);
      if (!modePlotter) cetakStatusKonfigurasi();
    }
  } else if (strncasecmp(cmd, "KI=", 3) == 0) {
    double val = atof(cmd + 3);
    if (val >= 0.0) {
      ki = val;
      pid.SetTunings(kp, ki, kd);
      if (!modePlotter) cetakStatusKonfigurasi();
    }
  } else if (strncasecmp(cmd, "KD=", 3) == 0) {
    double val = atof(cmd + 3);
    if (val >= 0.0) {
      kd = val;
      pid.SetTunings(kp, ki, kd);
      if (!modePlotter) cetakStatusKonfigurasi();
    }
  } else if (strncasecmp(cmd, "PID=", 4) == 0) {
    char* p1 = cmd + 4;
    char* c1 = strchr(p1, ',');
    char* c2 = c1 ? strchr(c1 + 1, ',') : nullptr;
    if (c1 && c2) {
      double nKp = atof(p1);
      double nKi = atof(c1 + 1);
      double nKd = atof(c2 + 1);
      if (nKp >= 0.0 && nKi >= 0.0 && nKd >= 0.0) {
        kp = nKp;
        ki = nKi;
        kd = nKd;
        pid.SetTunings(kp, ki, kd);
        if (!modePlotter) cetakStatusKonfigurasi();
      }
    }
  } else if (strncasecmp(cmd, "MAXPTC=", 7) == 0) {
    pwmPtcMax = constrain(atoi(cmd + 7), 0, 255);
    if (!modePlotter) {
      Serial.print("[OK] Batas maksimum PWM PTC diubah ke ");
      Serial.println(pwmPtcMax);
    }
  } else if (strncasecmp(cmd, "MINFAN=", 7) == 0 || strncasecmp(cmd, "MINPWM=", 7) == 0) {
    pwmKipasMin = constrain(atoi(cmd + 7), 0, 240);
    if (!modePlotter) {
      Serial.print("[OK] Batas minimum PWM kipas diubah ke ");
      Serial.println(pwmKipasMin);
    }
  } else if (strncasecmp(cmd, "RAMP=", 5) == 0) {
    pwmRampTurunStep = constrain(atoi(cmd + 5), 1, 50);
    if (!modePlotter) {
      Serial.print("[OK] Langkah turun PWM kipas diubah ke ");
      Serial.print(pwmRampTurunStep);
      Serial.println(" per 250ms");
    }
  } else if (strncasecmp(cmd, "PLOT=", 5) == 0) {
    modePlotter = (atoi(cmd + 5) != 0);
    if (!modePlotter) {
      Serial.println("[OK] Mode Serial Monitor (teks detail) aktif.");
      cetakStatusKonfigurasi();
    }
  } else if (strcasecmp(cmd, "MODE=AUTO") == 0) {
    modeAuto = true;
    if (sensorTerinisialisasi) {
      pid.SetMode(AUTOMATIC);
    }
    if (!modePlotter) Serial.println("[OK] Mode kontrol: AUTO (PID)");
  } else if (strcasecmp(cmd, "MODE=MAN") == 0) {
    modeAuto = false;
    pid.SetMode(MANUAL);
    if (!modePlotter) Serial.println("[OK] Mode kontrol: MANUAL");
  } else if (strncasecmp(cmd, "PTC=", 4) == 0) {
    if (!modeAuto) {
      pwmPtcManual = constrain(atoi(cmd + 4), 0, pwmPtcMax);
      if (!modePlotter) {
        Serial.print("[OK] PWM PTC manual diset ke ");
        Serial.println(pwmPtcManual);
      }
    }
  } else if (strncasecmp(cmd, "FAN=", 4) == 0 || strncasecmp(cmd, "PWM=", 4) == 0) {
    if (!modeAuto) {
      pwmFanManual = constrain(atoi(cmd + 4), 0, 255);
      if (!modePlotter) {
        Serial.print("[OK] PWM kipas manual diset ke ");
        Serial.println(pwmFanManual);
      }
    }
  } else if (!modePlotter) {
    Serial.println("[ERR] Perintah tidak dikenal. Ketik HELP untuk daftar perintah.");
  }
}

void bacaInputSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdIdx] = '\0';
      prosesPerintah(cmdBuf);
      cmdIdx = 0;
    } else if (cmdIdx < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdIdx++] = c;
    }
  }
}

void cetakSerialPlotter() {
  Serial.print("SP:");
  Serial.print(pidSetpoint, 2);
  Serial.print(" Suhu:");
  Serial.print(isnan(pidInput) ? 0.0 : pidInput, 2);
  Serial.print(" PID_Pct:");
  Serial.print(pidOutput, 1);
  Serial.print(" PWM_PTC:");
  Serial.print(pwmPtcAktif);
  Serial.print(" PWM_Fan:");
  Serial.println(pwmFanAktif);
}

void cetakStatusSiklus(float suhuAcuan) {
  if (modePlotter) {
    cetakSerialPlotter();
    return;
  }

  Serial.print("SP: ");
  Serial.print(pidSetpoint, 2);
  Serial.print(" C | SHT31: ");
  if (validasiSuhu(suhuSHTTerakhir)) {
    Serial.print(suhuSHTTerakhir, 2);
    Serial.print(" C (");
    Serial.print(lembapSHTTerakhir, 1);
    Serial.print("%)");
  } else {
    Serial.print("ERR");
  }

  Serial.print(" | DHT11: ");
  if (validasiSuhu(suhuDHTTerakhir)) {
    Serial.print(suhuDHTTerakhir, 1);
    Serial.print(" C (");
    Serial.print(lembapDHTTerakhir, 0);
    Serial.print("%)");
  } else {
    Serial.print("ERR");
  }

  Serial.print(" | Acuan[");
  Serial.print(sumberSensor);
  Serial.print("]: ");
  if (!isnan(suhuAcuan)) {
    Serial.print(pidInput, 2);
    Serial.print(" C");
  } else {
    Serial.print("NAN");
  }

  Serial.print(" | PID: ");
  Serial.print(pidOutput, 1);
  Serial.print("% | PTC: ");
  Serial.print(pwmPtcAktif);
  Serial.print(" | Fan: ");
  Serial.print(pwmFanAktif);
  Serial.print(" | MQTT:");
  Serial.print(mqttClient.connected() ? "OK" : "OFF");
  Serial.print(" | ");
  Serial.println(modeAuto ? "AUTO" : "MANUAL");
}

// =========================================================================
// 8. SETUP & LOOP UTAMA
// =========================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  // Konfigurasi pin driver L298N
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

  // Kunci arah putaran kipas Channel A (OUT1 +, OUT2 -)
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  analogWrite(PIN_ENA, 0);

  // Kunci polaritas pemanas PTC Channel B (OUT3 +, OUT4 -)
  digitalWrite(PIN_IN3, HIGH);
  digitalWrite(PIN_IN4, LOW);
  analogWrite(PIN_ENB, 0);

  // Inisialisasi bus I2C untuk SHT31 dengan batas waktu 50 ms
  Wire.setPins(PIN_SDA, PIN_SCL);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
  sht31Aktif = hubungkanSHT31();

  // Inisialisasi sensor DHT11
  dht.begin();
  delay(2000);

  // Inisialisasi PID Split-Range (-100% pendinginan s.d. +100% pemanasan)
  pid.SetOutputLimits(-100.0, 100.0);
  pid.SetSampleTime(INTERVAL_PID_MS);
  pid.SetMode(MANUAL);

  // Mulai koneksi Wi-Fi & konfigurasi MQTT
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);

  if (!modePlotter) {
    Serial.println("\n=== Sistem Kontrol Suhu Chamber Split-Range PID + MQTT ===");
    if (sht31Aktif) {
      Serial.print("SHT31 terdeteksi di alamat 0x");
      Serial.println(alamatSHT31, HEX);
    } else {
      Serial.println("PERINGATAN: SHT31 belum terdeteksi. Menunggu fallback DHT11...");
    }
    cetakStatusKonfigurasi();
    cetakBantuanSerial();
  }

  waktuPidTerakhir = millis() - INTERVAL_PID_MS;
  waktuDhtTerakhir = millis() - INTERVAL_DHT_MS;
  waktuReconnectTerakhir = millis() - INTERVAL_RECONNECT_MS;
}

void loop() {
  unsigned long sekarang = millis();

  bacaInputSerial();
  jagaKoneksiMqtt(sekarang);

  // Baca DHT11 sesuai interval minimum >= 2 detik
  if (sekarang - waktuDhtTerakhir >= INTERVAL_DHT_MS) {
    waktuDhtTerakhir = sekarang;
    bacaDHT11();
  }

  // Siklus pembacaan SHT31, pembaruan PID, Serial, dan kirim Telemetry MQTT
  if (sekarang - waktuPidTerakhir >= INTERVAL_PID_MS) {
    waktuPidTerakhir = sekarang;

    bacaSHT31();
    float suhuAcuan = pilihSuhuAcuan();

    if (!isnan(suhuAcuan)) {
      if (!sensorTerinisialisasi) {
        pidInput = suhuAcuan;
        sensorTerinisialisasi = true;
      } else {
        pidInput = FILTER_ALPHA * suhuAcuan + (1.0 - FILTER_ALPHA) * pidInput;
      }

      if (modeAuto) {
        if (pid.GetMode() == MANUAL) {
          pid.SetMode(AUTOMATIC);
        }
        pid.Compute();
        targetPwmPtc = hitungTargetPWMPtc(pidOutput, pidInput);
        targetPwmFan = hitungTargetPWMFan(pidOutput, pidInput);
      } else {
        targetPwmPtc = (pidInput >= SUHU_MAX_SAFETY) ? 0 : pwmPtcManual;
        targetPwmFan = pwmFanManual;
      }
    } else {
      if (pid.GetMode() == AUTOMATIC) {
        pid.SetMode(MANUAL);
      }
      sensorTerinisialisasi = false;
      pidOutput = 0.0;
      targetPwmPtc = 0;
      targetPwmFan = modeAuto ? PWM_FAILSAFE : pwmFanManual;
      if (!modePlotter) {
        Serial.println("PERINGATAN: Kedua sensor (SHT31 & DHT11) gagal dibaca!");
      }
    }

    terapkanPWMPtc(targetPwmPtc);
    kirimTelemetriMqtt();
    cetakStatusSiklus(suhuAcuan);
  }

  terapkanPWMKipas(targetPwmFan, sekarang);
}