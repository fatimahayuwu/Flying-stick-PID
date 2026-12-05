/*
  =====================================================
  FLYING STICK - PID + WiFi TCP + Serial, telemetri di KEDUA jalur
  =====================================================
  BOARD  : ESP32-C3 Super Mini  (Tools > USB CDC On Boot: Enabled)
  SENSOR : MPU6050   DRIVER : DRV8833   MOTOR : Coreless 8520

  SATU FIRMWARE UNTUK SATU GUI (gui_flying_stick.py, mode USB Serial ATAU WiFi TCP):
  - USB Serial : 115200 baud, telemetri T,... + P + A.
  - WiFi TCP   : port 3333, telemetri T,... + P + A (BARU: sama persis dengan USB).
  Telemetri di tiap jalur NYALA OTOMATIS selama GUI di jalur itu menanyakan Q
  (tiap 2 detik), dan MATI sendiri 5 detik setelah GUI berhenti bertanya.

  YANG BERUBAH DARI hw-final-serial-tcp.ino
  1. Telemetri T juga dikirim lewat TCP, dengan pengiriman NON-BLOCKING:
     kalau buffer WiFi penuh, sampel dibuang, loop PID tidak pernah menunggu.
  2. Penyimpanan flash tidak lagi terjadi saat ARMED (perintah S disimpan setelah
     DISARM/trip) dan tidak menulis ulang kalau nilainya sama.
  3. ARM ditolak kalau sudut stick > TILT_LIMIT_DEG (STICK_TERLALU_MIRING).
  4. Setpoint bawaan 0 derajat.
  5. Alasan reset terakhir dicetak saat boot dan dikirim ke GUI (BROWNOUT = masalah daya).
  6. Laporan P punya 3 kolom diagnosis tambahan: RSSI, jitter loop terburuk, heap bebas.
     (GUI lama tetap kompatibel karena hanya membaca 8 kolom pertama.)
  7. PWM_CAP: batas atas PWM (berguna kalau suplai motor 5 V, bukan 3.7 V).

  ATURAN:
  - Saat boot alat DISARMED: motor mati.
  - Motor baru aktif setelah perintah ARM.
  - Perintah DISARM (atau X) mematikan motor sampai ARM lagi.
  - Perintah S hanya MENGGANTI parameter (tidak meng-ARM).
  - Parameter dari S DISIMPAN di flash (saat DISARMED) dan dimuat lagi saat boot.

  PERINTAH (USB Serial 115200 atau TCP port 3333, satu baris + \n):
    S,kp,ki,kd,sp   ganti parameter
    ARM             aktifkan PID
    DISARM | X      matikan motor
    Q               minta laporan parameter (juga menyalakan telemetri 5 detik di jalur itu)
    IP              cetak IP ESP32
    M,duty,dir      tes motor manual (100..700, dir 1/-1), otomatis DISARM

  BALASAN:
    P,kp,ki,kd,sp,sp_limit,armed,tripped,rssi_dbm,jitter_us,heap_byte
    A,<perintah>,OK   |   A,<perintah>,ERR,<alasan>
    T,<ms>,<angle>,<gyro>,<setpoint>,<u>,<pwm>
    # teks debug

  Algoritma PID, filter, mapping PWM, pin: SAMA dengan firmware lama.
  =====================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <lwip/sockets.h>   // select/send non-blocking untuk telemetri TCP
#include <esp_system.h>      // esp_reset_reason()
#include <WiFiUdp.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

// Serial HARUS lewat USB-CDC. Kalau tidak, Serial memakai UART0 = GPIO20/21 yang
// bentrok dengan pin motor (IN2=20, IN1=21).
#if !ARDUINO_USB_CDC_ON_BOOT
  #error "Aktifkan Tools > USB CDC On Boot > Enabled, lalu upload ulang."
#endif

// =====================================================
// PENGATURAN WIFI
// =====================================================
// ESP32-C3 hanya mendukung WiFi 2.4 GHz.
// Kalau memakai hotspot HP, pastikan band-nya 2.4 GHz (bukan 5 GHz).
#define WIFI_SSID "pino es cup"
#define WIFI_PASS "12345678"

#define HOST_NAME "flyingstick"   // mDNS: flyingstick.local
#define TCP_PORT  3333            // port TCP server (GUI = client)
#define UDP_PORT  3334            // port beacon IP untuk tombol Refresh di GUI

// Isi 1 kalau ESP32-C3 Super Mini sulit konek WiFi (daya pancar diturunkan).
#define WIFI_TX_LOW 1

// Telemetri T,... lewat USB Serial:
//   0 = selalu mati,  1 = selalu nyala,  2 = OTOMATIS (nyala hanya saat GUI Serial menanyakan Q)
#define SERIAL_TELEMETRY 2

// Telemetri T,... lewat WiFi TCP (arti 0/1/2 sama seperti di atas):
//   2 = OTOMATIS: nyala hanya saat GUI TCP menanyakan Q (disarankan)
#define TCP_TELEMETRY 2
#define TCP_TELEM_HZ 50              // turunkan (mis. 25) kalau WiFi/daya jadi masalah

#define SERIAL_POLL_TIMEOUT_MS 5000  // mode 2: telemetri mati jika tidak ada Q selama ini

// 1 = radio WiFi tidak tidur (latensi rendah, arus/panas lebih besar). 0 = modem sleep.
#define WIFI_LOW_LATENCY 0

// =====================================================
// TIPE DATA (harus di atas semua fungsi, supaya prototipe otomatis Arduino IDE valid)
// =====================================================
struct LineBuf {
  char b[64];
  uint8_t n;
};

// ---------------- Pin ----------------
#define PIN_SDA 6
#define PIN_SCL 7
#define PIN_IN1 21
#define PIN_IN2 20

// ---------------- PWM ----------------
#define PWM_FREQ 20000
#define PWM_BITS 10
#define PWM_MAX 1023
// Batas atas duty yang dipakai PID. Kalau motor 3.7 V disuplai 5 V, pakai sekitar 757 (=1023*3.7/5).
// Kalau diubah, jalankan GUI dengan --pwm-max <nilai yang sama> supaya persen PWM benar.
#define PWM_CAP 1023

// ---------------- MPU6050 ----------------
#define MPU_ADDR 0x68
#define AX_ALONG 2
#define AX_SIDE 0
#define AX_GYRO 1
#define ALONG_POSITIVE 1
#define ANGLE_SIGN 1.0f
#define GYRO_SIGN 1.0f
#define MOTOR_SIGN 1.0f   // ubah ke -1 jika motor memperbesar kemiringan

// ---------------- Sistem ----------------
const float LOOP_HZ = 200.0f;
const float TELEM_HZ = 50.0f;
const float ALPHA = 0.995f;
const float TILT_LIMIT_DEG = 45.0f;  // batas sudut stick -> trip
const float SP_LIMIT_DEG = 20.0f;    // batas setpoint dari GUI

// ---------------- PID ----------------
// Ini HANYA nilai awal kalau belum pernah ada yang disimpan dari GUI.
float g_kp = 0.05f;
float g_ki = 0.0f;
float g_kd = 0.002f;
float g_setpoint = 0.0f;
float g_integ = 0.0f;
const float I_LIMIT = 0.30f;
const float U_BIAS = 0.0f;

// ---------------- Sensitive PWM ----------------
const int PWM_MIN_ACTIVE = 180;
const float PWM_INPUT_DEADBAND = 0.015f;

// ---------------- Kalibrasi ----------------
const int CAL_SAMPLES = 500;
const float ACC_LSB = 16384.0f;
const float GYRO_LSB = 65.5f;

// ---------------- Variabel global ----------------
float g_gyroBias = 0.0f;
float g_angle0 = 0.0f;
float g_angle = 0.0f;

bool g_armed = false;      // default DISARMED
bool g_tripped = false;
bool g_manualTest = false;
int g_manualDuty = 0;
int g_manualDir = 1;
int g_pwmSigned = 0;
bool g_pwmReady = false;
bool g_mpuOk = false;
int g_failCount = 0;

// Mode telemetri otomatis: kapan terakhir GUI Serial mengirim Q lewat USB
bool g_serialPolled = false;
uint32_t g_serialPollMs = 0;
// Sama untuk TCP: telemetri TCP hanya jalan kalau GUI TCP baru saja mengirim Q
bool g_tcpPolled = false;
uint32_t g_tcpPollMs = 0;

// Diagnosis (dikirim di baris P)
uint32_t g_jitMaxUs = 0;            // keterlambatan loop PID terburuk sejak laporan Q terakhir
const char* g_resetReason = "?";   // alasan reset terakhir (BROWNOUT = tegangan drop)

// Penyimpanan flash tertunda sampai DISARM
bool g_paramsDirty = false;
float g_saved[4] = {NAN, NAN, NAN, NAN};   // nilai yang sudah ada di flash

#ifdef ESP_ARDUINO_VERSION_MAJOR
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    #define PWM_NEW_API 1
  #endif
#endif

const char* resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT_PIN";
    case ESP_RST_SW:       return "SOFTWARE";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "UNKNOWN";
  }
}

// =====================================================
// MPU6050
// =====================================================
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuInit() {
  bool ok = true;
  ok &= mpuWrite(0x6B, 0x00);
  delay(100);
  ok &= mpuWrite(0x19, 0x00);
  ok &= mpuWrite(0x1A, 0x03);
  ok &= mpuWrite(0x1B, 0x08);   // gyro +/-500 dps
  ok &= mpuWrite(0x1C, 0x00);   // accel +/-2g
  return ok;
}

bool mpuRead(float acc[3], float gyr[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;

  int16_t r[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    r[i] = (int16_t)((hi << 8) | lo);
  }
  for (int i = 0; i < 3; i++) {
    acc[i] = r[i] / ACC_LSB;
    gyr[i] = r[i + 4] / GYRO_LSB;
  }
  return true;
}

// =====================================================
// PWM / MOTOR
// =====================================================
bool pwmInit() {
#ifdef PWM_NEW_API
  bool ok1 = ledcAttach(PIN_IN1, PWM_FREQ, PWM_BITS);
  bool ok2 = ledcAttach(PIN_IN2, PWM_FREQ, PWM_BITS);
  if (!ok1 || !ok2) {
    Serial.println("# ERROR PWM");
    return false;
  }
#else
  double f1 = ledcSetup(0, PWM_FREQ, PWM_BITS);
  double f2 = ledcSetup(1, PWM_FREQ, PWM_BITS);
  if (f1 <= 0 || f2 <= 0) return false;
  ledcAttachPin(PIN_IN1, 0);
  ledcAttachPin(PIN_IN2, 1);
#endif
  Serial.println("# PWM SIAP");
  return true;
}

void pwmWrite(int in1, int in2) {
  in1 = constrain(in1, 0, PWM_MAX);
  in2 = constrain(in2, 0, PWM_MAX);
  if (!g_pwmReady) return;
#ifdef PWM_NEW_API
  ledcWrite(PIN_IN1, in1);
  ledcWrite(PIN_IN2, in2);
#else
  ledcWrite(0, in1);
  ledcWrite(1, in2);
#endif
}

// PWM langsung (tanpa kompensasi minimum)
void setMotorRaw(int signedDuty) {
  signedDuty = constrain(signedDuty, -PWM_CAP, PWM_CAP);
  int duty = abs(signedDuty);
  if (duty == 0) {
    pwmWrite(0, 0);
    g_pwmSigned = 0;
  } else if (signedDuty > 0) {
    pwmWrite(duty, 0);
    g_pwmSigned = duty;
  } else {
    pwmWrite(0, duty);
    g_pwmSigned = -duty;
  }
}

// Output PID (-1..1) -> PWM dengan deadband + PWM minimum
void setMotor(float u) {
  u = constrain(u, -1.0f, 1.0f);
  float magnitude = fabsf(u);
  if (magnitude <= PWM_INPUT_DEADBAND) {
    setMotorRaw(0);
    return;
  }
  float normalized = (magnitude - PWM_INPUT_DEADBAND) / (1.0f - PWM_INPUT_DEADBAND);
  normalized = constrain(normalized, 0.0f, 1.0f);
  int duty = PWM_MIN_ACTIVE + (int)(normalized * (PWM_CAP - PWM_MIN_ACTIVE) + 0.5f);
  duty = constrain(duty, PWM_MIN_ACTIVE, PWM_CAP);
  if (u > 0) setMotorRaw(duty);
  else setMotorRaw(-duty);
}

// =====================================================
// SUDUT
// =====================================================
float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

const float ALONG_SGN = ALONG_POSITIVE ? 1.0f : -1.0f;
const float SIDE_SGN = ((((AX_GYRO + 1) % 3) == AX_SIDE) ? 1.0f : -1.0f) * ALONG_SGN;

float accAngleRaw(const float acc[3]) {
  return atan2f(SIDE_SGN * acc[AX_SIDE], ALONG_SGN * acc[AX_ALONG]) * 180.0f / PI;
}

bool calibrate() {
  Serial.println("# KALIBRASI MPU6050 - TAHAN STIK TEGAK DAN DIAM");
  float sumAcc[3] = {0, 0, 0};
  float sumGyro = 0;
  int good = 0;
  float acc[3], gyr[3];

  for (int i = 0; i < CAL_SAMPLES; i++) {
    if (mpuRead(acc, gyr)) {
      for (int k = 0; k < 3; k++) sumAcc[k] += acc[k];
      sumGyro += gyr[AX_GYRO];
      good++;
    }
    delay(4);
  }
  if (good < CAL_SAMPLES / 2) return false;

  float avgAcc[3] = {sumAcc[0] / good, sumAcc[1] / good, sumAcc[2] / good};
  g_angle0 = accAngleRaw(avgAcc);
  g_gyroBias = sumGyro / good;
  g_angle = 0;

  Serial.printf("# GYRO BIAS: %.3f\n", g_gyroBias);
  Serial.printf("# SUDUT NOL: %.2f\n", g_angle0);
  Serial.println("# KALIBRASI SELESAI");
  return true;
}

// =====================================================
// PENYIMPANAN PARAMETER (flash / NVS)
// =====================================================
static Preferences prefs;

// Dipanggil saat boot: pakai nilai terakhir dari GUI kalau ada dan valid.
void loadParams() {
  if (!prefs.begin("fstick", false)) {
    Serial.println("# NVS GAGAL DIBUKA, PAKAI NILAI AWAL");
    return;
  }
  if (!prefs.isKey("kp")) {
    Serial.println("# BELUM ADA PARAMETER TERSIMPAN, PAKAI NILAI AWAL");
    prefs.end();
    return;
  }
  float kp = prefs.getFloat("kp", g_kp);
  float ki = prefs.getFloat("ki", g_ki);
  float kd = prefs.getFloat("kd", g_kd);
  float sp = prefs.getFloat("sp", g_setpoint);
  prefs.end();

  // Validasi ulang, jaga-jaga data rusak
  if (isfinite(kp) && isfinite(ki) && isfinite(kd) && isfinite(sp) &&
      kp >= 0 && ki >= 0 && kd >= 0 && kp <= 10 && ki <= 10 && kd <= 10 &&
      fabsf(sp) <= SP_LIMIT_DEG) {
    g_kp = kp;
    g_ki = ki;
    g_kd = kd;
    g_setpoint = sp;
    g_saved[0] = kp; g_saved[1] = ki; g_saved[2] = kd; g_saved[3] = sp;
    Serial.printf("# PARAMETER DIMUAT DARI FLASH: KP %.4f KI %.4f KD %.4f SP %.2f\n",
                  g_kp, g_ki, g_kd, g_setpoint);
  } else {
    Serial.println("# PARAMETER TERSIMPAN TIDAK VALID, PAKAI NILAI AWAL");
  }
}

// Dipanggil hanya saat perintah S berhasil (bukan tiap loop, supaya flash awet).
void saveParams() {
  // Nilai sama dengan yang ada di flash -> jangan tulis (flash awet, loop tidak tertahan)
  if (g_saved[0] == g_kp && g_saved[1] == g_ki && g_saved[2] == g_kd && g_saved[3] == g_setpoint) {
    return;
  }
  if (!prefs.begin("fstick", false)) {
    Serial.println("# GAGAL MENYIMPAN PARAMETER");
    return;
  }
  prefs.putFloat("kp", g_kp);
  prefs.putFloat("ki", g_ki);
  prefs.putFloat("kd", g_kd);
  prefs.putFloat("sp", g_setpoint);
  prefs.end();
  g_saved[0] = g_kp; g_saved[1] = g_ki; g_saved[2] = g_kd; g_saved[3] = g_setpoint;
  Serial.println("# PARAMETER TERSIMPAN");
}

// =====================================================
// KOMUNIKASI (Serial + TCP memakai parser yang sama)
// =====================================================
static WiFiServer tcpServer(TCP_PORT);
static WiFiClient tcpClient;
static WiFiUDP udp;
static bool g_serverStarted = false;

// ---- TCP non-blocking -------------------------------------------------
// WiFiClient::write() bisa menunggu sampai beberapa detik kalau buffer kirim penuh
// (laptop lambat membaca / paket hilang). Itu akan menghentikan loop PID. Karena itu
// semua tulis ke TCP didahului cek "boleh menulis" (select dengan timeout 0).
// lwIP menandai socket writable hanya kalau sisa buffer kirim jauh lebih besar dari
// satu baris, jadi pengiriman berikutnya tidak akan terpotong.
static bool tcpWritable() {
  if (!(tcpClient && tcpClient.connected())) return false;
  int fd = tcpClient.fd();
  if (fd < 0) return false;
  fd_set ws;
  FD_ZERO(&ws);
  FD_SET(fd, &ws);
  struct timeval tv = {0, 0};
  return lwip_select(fd + 1, NULL, &ws, NULL, &tv) > 0;
}

// Kirim satu baris telemetri lewat TCP. Mengembalikan false kalau sampel dibuang.
static bool tcpSendNB(const char* buf, int n) {
  if (!tcpWritable()) return false;
  return lwip_send(tcpClient.fd(), buf, n, MSG_DONTWAIT) == n;
}

// Laporan parameter aktif ke satu tujuan
// Kolom 1-8 sama seperti firmware lama; kolom 9-11 = diagnosis (RSSI, jitter loop, heap).
void sendParams(Print& out) {
  int rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  out.printf("P,%.4f,%.4f,%.4f,%.2f,%.1f,%d,%d,%d,%lu,%lu\n",
             g_kp, g_ki, g_kd, g_setpoint, SP_LIMIT_DEG,
             g_armed ? 1 : 0, g_tripped ? 1 : 0,
             rssi, (unsigned long)g_jitMaxUs, (unsigned long)ESP.getFreeHeap());
}

// Laporan ke semua tujuan (dipanggil HANYA saat ada perubahan)
void broadcastParams() {
  sendParams(Serial);
  if (tcpWritable()) sendParams(tcpClient);
}

void ack(Print& out, const char* cmd) { out.printf("A,%s,OK\n", cmd); }
void nak(Print& out, const char* cmd, const char* why) { out.printf("A,%s,ERR,%s\n", cmd, why); }

void processLine(const char* s, Print& out) {
  // ---- ARM ----
  if (strcasecmp(s, "ARM") == 0) {
    if (!g_pwmReady) { nak(out, "ARM", "PWM_BELUM_SIAP"); return; }
    if (!g_mpuOk) { nak(out, "ARM", "SENSOR_BELUM_SIAP"); return; }
    if (fabsf(g_angle) > TILT_LIMIT_DEG) { nak(out, "ARM", "STICK_TERLALU_MIRING"); return; }
    g_manualTest = false;
    g_integ = 0;
    g_failCount = 0;
    g_tripped = false;
    g_armed = true;
    Serial.println("# ARMED");
    ack(out, "ARM");
    broadcastParams();
    return;
  }
  // ---- DISARM / X ----
  if (strcasecmp(s, "DISARM") == 0 || strcasecmp(s, "X") == 0) {
    g_armed = false;
    g_manualTest = false;
    g_manualDuty = 0;
    g_integ = 0;
    setMotorRaw(0);
    Serial.println("# DISARMED");
    ack(out, "DISARM");
    broadcastParams();
    return;
  }

  // ---- IP ----
  if (strcasecmp(s, "IP") == 0) {
    if (WiFi.status() == WL_CONNECTED) {
      out.printf("# IP ESP32: %s  PORT: %d\n", WiFi.localIP().toString().c_str(), TCP_PORT);
    } else {
      out.println("# WIFI BELUM TERHUBUNG");
    }
    return;
  }

  // ---- Q ----
  if (strcasecmp(s, "Q") == 0) {
    Print* usb = &Serial;
    Print* tcp = &tcpClient;
    if (&out == usb) {            // Q datang dari USB -> GUI Serial sedang terhubung
      g_serialPolled = true;
      g_serialPollMs = millis();
    } else if (&out == tcp) {     // Q datang dari WiFi -> GUI TCP sedang terhubung
      g_tcpPolled = true;
      g_tcpPollMs = millis();
    }
    sendParams(out);
    g_jitMaxUs = 0;               // jendela jitter baru
    return;
  }

  // ---- M,duty,dir ----
  if ((s[0] == 'M' || s[0] == 'm') && s[1] == ',') {
    int duty = 0, dir = 0;
    if (sscanf(s + 2, "%d,%d", &duty, &dir) == 2 &&
        duty >= 100 && duty <= 700 && (dir == 1 || dir == -1)) {
      if (!g_pwmReady) { nak(out, "M", "PWM_BELUM_SIAP"); return; }
      g_armed = false;
      g_integ = 0;
      g_manualDuty = duty;
      g_manualDir = dir;
      g_manualTest = true;
      ack(out, "M");
      broadcastParams();
    } else {
      nak(out, "M", "FORMAT_M,400,1");
    }
    return;
  }

  // ---- S,kp,ki,kd,sp ----
  if ((s[0] == 'S' || s[0] == 's') && s[1] == ',') {
    float kp, ki, kd, sp;
    if (sscanf(s + 2, "%f,%f,%f,%f", &kp, &ki, &kd, &sp) != 4 ||
        !isfinite(kp) || !isfinite(ki) || !isfinite(kd) || !isfinite(sp)) {
      nak(out, "S", "FORMAT");
      return;
    }
    if (kp < 0 || ki < 0 || kd < 0 || kp > 10 || ki > 10 || kd > 10) {
      nak(out, "S", "GAIN_DI_LUAR_0_SAMPAI_10");
      return;
    }
    if (fabsf(sp) > SP_LIMIT_DEG) {
      nak(out, "S", "SETPOINT_DI_LUAR_BATAS");
      return;
    }
    g_kp = kp;
    g_ki = ki;
    g_kd = kd;
    g_setpoint = sp;
    g_integ = 0;              // reset integral supaya tidak melompat
    // PENTING: S tidak mengubah status ARM.
    Serial.printf("# PARAM: KP %.4f KI %.4f KD %.4f SP %.2f\n", g_kp, g_ki, g_kd, g_setpoint);
    // Simpan ke flash hanya saat DISARMED: tulis flash bisa menahan CPU beberapa ms.
    if (g_armed) {
      g_paramsDirty = true;   // disimpan otomatis begitu DISARM / trip
    } else {
      saveParams();
    }
    ack(out, "S");
    broadcastParams();
    return;
  }

  nak(out, "?", "PERINTAH_TIDAK_DIKENAL");
}

static LineBuf serialLB = {{0}, 0};
static LineBuf tcpLB = {{0}, 0};

// Baca byte yang tersedia, proses per baris. Tidak pernah menunggu.
void pump(Stream& in, LineBuf& lb, Print& out) {
  while (in.available()) {
    char c = (char)in.read();
    if (c == '\n' || c == '\r') {
      if (lb.n > 0) {
        lb.b[lb.n] = '\0';
        processLine(lb.b, out);
      }
      lb.n = 0;
    } else if (lb.n < sizeof(lb.b) - 1) {
      lb.b[lb.n++] = c;
    } else {
      lb.n = 0;   // baris terlalu panjang -> buang
    }
  }
}

void handleSerial() { pump(Serial, serialLB, Serial); }

void handleTcp() {
  if (!g_serverStarted) return;

  // Satu klien saja: klien baru menggantikan yang lama.
  WiFiClient nc = tcpServer.available();
  if (nc) {
    if (tcpClient) tcpClient.stop();
    tcpClient = nc;
    tcpClient.setNoDelay(true);
    tcpLB.n = 0;
    g_tcpPolled = false;     // telemetri TCP baru nyala setelah GUI mengirim Q
    Serial.printf("# TCP KLIEN: %s\n", tcpClient.remoteIP().toString().c_str());
    tcpClient.printf("# RESET_REASON: %s\n", g_resetReason);
    sendParams(tcpClient);   // GUI langsung tahu parameter + status ARM
  }

  if (tcpClient) {
    // Baca perintah hanya kalau balasan bisa langsung ditulis (tidak memblokir loop PID).
    // Kalau tidak, perintah menunggu di buffer penerima dan diproses di putaran berikutnya.
    if (tcpClient.connected()) {
      if (tcpWritable()) pump(tcpClient, tcpLB, tcpClient);
    } else {
      tcpClient.stop();
      g_tcpPolled = false;
    }
  }
}

// WiFi: tidak pernah blocking. Cek tiap 500 ms, coba ulang tiap 10 detik.
void wifiService() {
  static uint32_t tCheck = 0, tBeacon = 0, tTry = 0, tPrint = 0;
  static bool wasUp = false;
  uint32_t ms = millis();
  if (ms - tCheck < 500) return;
  tCheck = ms;

  bool up = (WiFi.status() == WL_CONNECTED);
  pinMode(8, OUTPUT);
  digitalWrite(8, up ? LOW : ((millis() / 500) % 2));  // nyala tetap = WiFi OK, kedip = belum

  if (up && !wasUp) {
    Serial.printf("# WIFI OK, IP: %s\n", WiFi.localIP().toString().c_str());
    if (!g_serverStarted) {
      tcpServer.begin();
      g_serverStarted = true;
    }
    MDNS.end();
    if (MDNS.begin(HOST_NAME)) MDNS.addService("flyingstick", "tcp", TCP_PORT);
    Serial.printf("# TCP SERVER PORT %d, mDNS %s.local\n", TCP_PORT, HOST_NAME);
  }
  if (!up && wasUp) {
    Serial.println("# WIFI TERPUTUS");
    if (tcpClient) tcpClient.stop();
  }
  wasUp = up;

  // Cetak status/IP tiap 5 detik, supaya tetap terlihat walau Serial Monitor dibuka belakangan
  if (ms - tPrint >= 5000) {
    tPrint = ms;
    if (up) {
      Serial.printf("# IP ESP32: %s  PORT: %d\n", WiFi.localIP().toString().c_str(), TCP_PORT);
    } else {
      Serial.printf("# WIFI BELUM TERHUBUNG (SSID: %s)\n", WIFI_SSID);
    }
  }

  if (!up) {
    if (ms - tTry > 10000) {
      tTry = ms;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }

  // Beacon UDP berisi IP, dipakai tombol Refresh di GUI
  if (ms - tBeacon >= 2000) {
    tBeacon = ms;
    udp.beginPacket(WiFi.broadcastIP(), UDP_PORT);
    udp.printf("FLYINGSTICK,%s,%d", WiFi.localIP().toString().c_str(), TCP_PORT);
    udp.endPacket();
  }
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.setTxTimeoutMs(0);   // jangan pernah blocking kalau PC tidak membaca USB
  Serial.println();
  Serial.println("# FLYING STICK WIFI + SERIAL TELEMETRI");
  g_resetReason = resetReasonText(esp_reset_reason());
  Serial.printf("# RESET REASON: %s\n", g_resetReason);

  loadParams();               // pakai nilai terakhir dari GUI (kalau ada)

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);

  g_pwmReady = pwmInit();
  setMotorRaw(0);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  g_mpuOk = false;
  if (!mpuInit()) {
    Serial.println("# MPU6050 TIDAK TERDETEKSI");
  } else if (!calibrate()) {
    Serial.println("# KALIBRASI GAGAL");
  } else {
    g_mpuOk = true;
    Serial.println("# MPU6050 SIAP");
  }

  // WiFi dimulai SETELAH kalibrasi supaya radio tidak mengganggu pembacaan
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOST_NAME);
#if WIFI_LOW_LATENCY
  WiFi.setSleep(false);       // latensi rendah
#else
  WiFi.setSleep(true);        // hemat daya
#endif
#if WIFI_TX_LOW
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
#endif
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("# MENGHUBUNGKAN WIFI: %s\n", WIFI_SSID);

  g_armed = false;
  Serial.println("# STATUS: DISARMED (kirim ARM untuk mengaktifkan)");
  Serial.printf("# PWM MIN ACTIVE: %d\n", PWM_MIN_ACTIVE);
}

// =====================================================
// LOOP
// =====================================================
// Apakah telemetri T,... sedang harus dikirim lewat USB Serial?
bool serialTelemetryActive() {
#if SERIAL_TELEMETRY == 1
  return true;
#elif SERIAL_TELEMETRY == 2
  return g_serialPolled && (millis() - g_serialPollMs) < SERIAL_POLL_TIMEOUT_MS;
#else
  return false;
#endif
}

// Apakah telemetri T,... sedang harus dikirim lewat WiFi TCP?
bool tcpTelemetryActive() {
#if TCP_TELEMETRY == 1
  return g_serverStarted;
#elif TCP_TELEMETRY == 2
  return g_serverStarted && g_tcpPolled && (millis() - g_tcpPollMs) < SERIAL_POLL_TIMEOUT_MS;
#else
  return false;
#endif
}

static int makeTelemetry(char* b, size_t sz, uint32_t ms, float gyro, float u) {
  return snprintf(b, sz, "T,%lu,%.2f,%.2f,%.2f,%.3f,%d\n",
                  (unsigned long)ms, g_angle, gyro, g_setpoint, u, g_pwmSigned);
}

void loop() {
  static uint32_t tPrev = micros();
  static uint32_t tTelem = 0;
  static uint32_t tTelemTcp = 0;

  const uint32_t loopUs = (uint32_t)(1000000.0f / LOOP_HZ);
  const uint32_t telemMs = (uint32_t)(1000.0f / TELEM_HZ);
  const uint32_t telemMsTcp = (uint32_t)(1000.0f / TCP_TELEM_HZ);

  handleSerial();
  handleTcp();
  wifiService();

  // Simpan parameter yang tertunda (hanya saat motor tidak dikontrol PID)
  if (g_paramsDirty && !g_armed) {
    g_paramsDirty = false;
    saveParams();
  }

  uint32_t now = micros();
  if ((uint32_t)(now - tPrev) < loopUs) return;
  uint32_t period = now - tPrev;
  if (period > loopUs && (period - loopUs) > g_jitMaxUs) g_jitMaxUs = period - loopUs;
  float dt = (now - tPrev) * 1.0e-6f;
  tPrev = now;
  if (dt > 0.05f) dt = 0.05f;

  // Tes motor manual (hanya saat DISARMED)
  if (g_manualTest && !g_armed) {
    setMotorRaw(g_manualDir * g_manualDuty);
    return;
  }

  if (!g_mpuOk) {
    setMotorRaw(0);
    return;
  }

  float acc[3], gyr[3];
  if (!mpuRead(acc, gyr)) {
    g_failCount++;
    if (g_failCount >= 5 && !g_tripped) {
      g_tripped = true;
      g_armed = false;
      g_manualTest = false;
      setMotorRaw(0);
      Serial.println("# FAULT MPU6050");
      broadcastParams();
    }
    return;
  }
  g_failCount = 0;

  // Complementary filter (selalu jalan, juga saat DISARMED)
  float gyro = ANGLE_SIGN * GYRO_SIGN * (gyr[AX_GYRO] - g_gyroBias);
  float accAng = ANGLE_SIGN * wrap180(accAngleRaw(acc) - g_angle0);
  g_angle = ALPHA * (g_angle + gyro * dt) + (1.0f - ALPHA) * accAng;

  // Proteksi kemiringan (hanya relevan saat motor aktif)
  if (g_armed && fabsf(g_angle) > TILT_LIMIT_DEG) {
    g_tripped = true;
    g_armed = false;
    g_integ = 0;
    setMotorRaw(0);
    Serial.printf("# TRIP: SUDUT MELEBIHI %.0f DERAJAT\n", TILT_LIMIT_DEG);
    broadcastParams();
  }

  float u = 0.0f;

  if (g_armed && !g_tripped) {
    // ---- PID (identik dengan firmware lama) ----
    float error = g_setpoint - g_angle;
    float pTerm = g_kp * error;
    float dTerm = -g_kd * gyro;                       // derivative on measurement
    float uTry = pTerm + dTerm + U_BIAS + g_ki * g_integ;

    bool sat = fabsf(uTry) >= 1.0f;
    if (!sat || (uTry * error < 0)) g_integ += error * dt;

    if (g_ki > 1.0e-6f) {
      float lim = I_LIMIT / g_ki;
      g_integ = constrain(g_integ, -lim, lim);
    }

    u = pTerm + dTerm + U_BIAS + g_ki * g_integ;
    u = constrain(u, -1.0f, 1.0f);

    setMotor(MOTOR_SIGN * u);
  } else {
    g_integ = 0;
    setMotorRaw(0);
  }

  bool wantSer = serialTelemetryActive();
  bool wantTcp = tcpTelemetryActive();
  if (wantSer || wantTcp) {
    uint32_t ms = millis();
    char tl[96];
    if (wantSer && (ms - tTelem) >= telemMs) {
      tTelem = ms;
      int n = makeTelemetry(tl, sizeof(tl), ms, gyro, u);
      if (n > 0) Serial.write((const uint8_t*)tl, n);
    }
    if (wantTcp && (ms - tTelemTcp) >= telemMsTcp) {
      tTelemTcp = ms;
      int n = makeTelemetry(tl, sizeof(tl), ms, gyro, u);
      if (n > 0) tcpSendNB(tl, n);   // buffer penuh -> sampel dibuang, loop tidak menunggu
    }
  }
}
