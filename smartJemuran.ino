/*
 * ============================================================
 *                 JEMURAN CERDAS  -  ESP32
 * ============================================================
 *  Alur kerja:
 *   - Awal  : pintu TERBUKA, jemuran di LUAR, kipas MATI
 *   - Hujan : motor MUNDUR  -> pintu MENUTUP pelan (+1 derajat) -> kipas NYALA
 *   - Reda  : pintu MEMBUKA pelan (+1 derajat) -> motor MAJU -> kipas MATI
 *
 *  Wiring:
 *   Servo atas  (sinyal)  -> GPIO 33
 *   Servo bawah (sinyal)  -> GPIO 32
 *   LCD I2C 16x2          -> SDA GPIO 21, SCL GPIO 22
 *   Sensor hujan (AO)     -> GPIO 34   (MAKS 3.3V! VCC sensor ke 3.3V)
 *   Driver motor BTS7960  -> RPWM GPIO 25, LPWM GPIO 26
 *                            (R_EN & L_EN disambung ke VCC / HIGH)
 *   Kipas (relay/MOSFET)  -> GPIO 27
 *
 *  Library (install lewat Library Manager):
 *   - "ESP32Servo" by Kevin Harrington  (pakai v3.x kalau board ESP32 v3.x)
 *   - "LiquidCrystal I2C" by Frank de Brabander
 * ============================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <LiquidCrystal_I2C.h>

// ============================================================
//  PIN
// ============================================================
const uint8_t PIN_SERVO_ATAS   = 33;
const uint8_t PIN_SERVO_BAWAH  = 32;
const uint8_t PIN_SENSOR_HUJAN = 34;
const uint8_t PIN_RPWM         = 25;
const uint8_t PIN_LPWM         = 26;
const uint8_t PIN_FAN          = 27;
const uint8_t PIN_SDA          = 21;
const uint8_t PIN_SCL          = 22;

// ============================================================
//  >>>>>>>>>>>>>>  PENGATURAN (UBAH DI SINI)  <<<<<<<<<<<<<<<
// ============================================================

// ---------- Motor jemuran ----------
int   kecepatanMotor = 100;   // kecepatan PWM motor, 0 - 255
float lamaMundur     = 4.0;   // detik, motor MUNDUR (memasukkan jemuran)
float lamaMaju       = 4.0;   // detik, motor MAJU   (mengeluarkan jemuran)
// Kalau arah motor kebalik, tukar kabel motor (M+ / M-) atau tukar PIN_RPWM <-> PIN_LPWM

// ---------- Servo pintu ----------
int servoAtasBuka   = 0;      // derajat, posisi awal (BUKA) servo atas
int servoAtasTutup  = 90;     // derajat, posisi TUTUP servo atas
int servoBawahBuka  = 90;     // derajat, posisi awal (BUKA) servo bawah
int servoBawahTutup = 0;      // derajat, posisi TUTUP servo bawah
int kecepatanServo  = 15;     // ms jeda tiap gerak 1 derajat (kecil = cepat, besar = pelan)
                              // contoh: 15 ms x 90 derajat = +-1.35 detik

// ---------- Sensor hujan ----------
// Sensor hujan biasa: KERING = nilai tinggi (~4095), BASAH = nilai turun.
// Lihat nilai asli di Serial Monitor / halaman "ADC" di LCD untuk kalibrasi.
int   batasHujan       = 3000; // nilai DI BAWAH ini dihitung HUJAN
int   batasReda        = 4000; // nilai DI ATAS ini dihitung REDA (buat >= batasHujan)
float konfirmasiHujan  = 1.0;  // detik, sensor harus basah terus segini lama baru dianggap hujan
float konfirmasiReda   = 5.0;  // detik, sensor harus kering terus segini lama baru dianggap reda

// ---------- Lain-lain ----------
float jedaAntarTahap   = 0.5;  // detik, jeda antara motor <-> pintu <-> kipas
float lamaHalamanLCD   = 4.0;  // detik, ganti halaman LCD tiap segini
const bool    FAN_AKTIF_HIGH = true;  // false kalau pakai relay aktif-LOW
const uint8_t LCD_ALAMAT     = 0x27;  // coba 0x3F kalau LCD tidak tampil
const int     SERVO_MIN_US   = 500;   // lebar pulsa 0 derajat (SG90/MG90/MG996R umumnya 500)
const int     SERVO_MAX_US   = 2400;  // lebar pulsa 180 derajat

// ============================================================
//  PWM motor (LEDC). Channel 4 & 5 dipakai supaya tidak bentrok
//  dengan channel servo (ESP32Servo pakai timer 0 -> channel 0,1)
// ============================================================
const uint32_t MOTOR_PWM_FREQ = 1000;  // Hz
const uint8_t  MOTOR_PWM_RES  = 8;     // bit -> duty 0..255
const uint8_t  CH_RPWM        = 4;
const uint8_t  CH_LPWM        = 5;

// ============================================================
//  Objek
// ============================================================
Servo servoAtas;
Servo servoBawah;
LiquidCrystal_I2C lcd(LCD_ALAMAT, 16, 2);

// ============================================================
//  Karakter custom LCD (5x8)
// ============================================================
const uint8_t IKON_MATAHARI_A = 0;
const uint8_t IKON_HUJAN      = 1;
const uint8_t IKON_TETES      = 2;
const uint8_t IKON_BAJU       = 3;
const uint8_t IKON_KIPAS_A    = 4;
const uint8_t IKON_KIPAS_B    = 5;
const uint8_t IKON_RUMAH      = 6;
const uint8_t IKON_MATAHARI_B = 7;

// karakter bawaan ROM LCD HD44780
const uint8_t PANAH_KANAN    = 0x7E;
const uint8_t PANAH_KIRI     = 0x7F;
const uint8_t BLOK_PENUH     = 0xFF;
const uint8_t SIMBOL_DERAJAT = 0xDF;

uint8_t bmpMatahariA[8] = {
  0b00100,
  0b10101,
  0b01110,
  0b11111,
  0b01110,
  0b10101,
  0b00100,
  0b00000
};
uint8_t bmpMatahariB[8] = {
  0b00000,
  0b10001,
  0b01110,
  0b01110,
  0b01110,
  0b10001,
  0b00000,
  0b00000
};
uint8_t bmpHujan[8] = {
  0b00110,
  0b01111,
  0b11111,
  0b11111,
  0b00000,
  0b01010,
  0b00000,
  0b10100
};
uint8_t bmpTetes[8] = {
  0b00100,
  0b00100,
  0b01010,
  0b01010,
  0b10001,
  0b10001,
  0b01110,
  0b00000
};
uint8_t bmpBaju[8] = {
  0b00000,
  0b11011,
  0b11111,
  0b11111,
  0b01110,
  0b01110,
  0b01110,
  0b00000
};
uint8_t bmpKipasA[8] = {
  0b00000,
  0b00100,
  0b00100,
  0b11111,
  0b00100,
  0b00100,
  0b00000,
  0b00000
};
uint8_t bmpKipasB[8] = {
  0b00000,
  0b10001,
  0b01010,
  0b00100,
  0b01010,
  0b10001,
  0b00000,
  0b00000
};
uint8_t bmpRumah[8] = {
  0b00100,
  0b01110,
  0b11111,
  0b10001,
  0b10101,
  0b10101,
  0b11111,
  0b00000
};

// ============================================================
//  Status
// ============================================================
bool jemuranDiDalam = false;      // false = jemuran di luar (pintu buka)
int  posAtas  = 0;                // posisi servo saat ini
int  posBawah = 0;
int  nilaiSensor = 4095;

bool          sedangCek     = false;   // lagi menghitung konfirmasi hujan/reda
unsigned long waktuMulaiCek = 0;

unsigned long waktuMulaiJemur = 0;     // kapan jemuran keluar
unsigned long waktuMulaiKipas = 0;     // kapan kipas nyala

unsigned long waktuBacaSensor   = 0;
unsigned long waktuLog          = 0;
unsigned long waktuAnimasi      = 0;
unsigned long waktuGantiHalaman = 0;
uint8_t       halaman       = 0;
uint8_t       layarTerakhir = 255;     // 255 = paksa clear + gambar ulang
uint16_t      frame         = 0;

// ============================================================
//  Utilitas
// ============================================================
unsigned long detikKeMs(float detik) {
  if (detik <= 0) return 0;
  return (unsigned long)(detik * 1000.0f + 0.5f);
}

void jeda() {
  delay(detikKeMs(jedaAntarTahap));
}

// tulis teks di (kol, baris) lalu isi sisa lebar dengan spasi (anti sisa karakter lama)
void tulisTeks(uint8_t kol, uint8_t baris, const char *teks, uint8_t lebar) {
  lcd.setCursor(kol, baris);
  uint8_t n = 0;
  while (teks[n] != '\0' && n < lebar) {
    lcd.write((uint8_t)teks[n]);
    n++;
  }
  while (n < lebar) {
    lcd.write((uint8_t)' ');
    n++;
  }
}

void tulisIkon(uint8_t kol, uint8_t baris, uint8_t ikon) {
  lcd.setCursor(kol, baris);
  lcd.write(ikon);
}

void gambarBar(uint8_t kol, uint8_t baris, uint8_t lebar, int persen) {
  persen = constrain(persen, 0, 100);
  uint8_t isi = (uint8_t)((persen * lebar + 50) / 100);
  lcd.setCursor(kol, baris);
  for (uint8_t i = 0; i < lebar; i++) {
    uint8_t c = (i < isi) ? BLOK_PENUH : (uint8_t)'.';
    lcd.write(c);
  }
}

void formatWaktu(unsigned long ms, char *buf, size_t len) {
  unsigned long total = ms / 1000UL;
  unsigned long jam   = total / 3600UL;
  if (jam > 99) jam = 99;
  snprintf(buf, len, "%02lu:%02lu:%02lu", jam, (total / 60UL) % 60UL, total % 60UL);
}

void kedipLayar(uint8_t kali) {
  for (uint8_t i = 0; i < kali; i++) {
    lcd.noBacklight();
    delay(150);
    lcd.backlight();
    delay(150);
  }
}

// ============================================================
//  Sensor hujan
// ============================================================
int bacaSensorHujan() {
  long total = 0;
  const int SAMPEL = 10;
  for (int i = 0; i < SAMPEL; i++) {
    total += analogRead(PIN_SENSOR_HUJAN);
    delayMicroseconds(200);
  }
  return (int)(total / SAMPEL);
}

int persenBasah(int nilai) {
  long p = (4095L - nilai) * 100L / 4095L;
  return constrain((int)p, 0, 100);
}

// ============================================================
//  Kipas
// ============================================================
void kipas(bool nyala) {
  digitalWrite(PIN_FAN, (nyala == FAN_AKTIF_HIGH) ? HIGH : LOW);
  Serial.println(nyala ? F("[KIPAS] NYALA") : F("[KIPAS] MATI"));
}

// ============================================================
//  Motor (BTS7960)
// ============================================================
void setupMotorPWM() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(PIN_RPWM, MOTOR_PWM_FREQ, MOTOR_PWM_RES, CH_RPWM);
  ledcAttachChannel(PIN_LPWM, MOTOR_PWM_FREQ, MOTOR_PWM_RES, CH_LPWM);
#else
  ledcSetup(CH_RPWM, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcSetup(CH_LPWM, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcAttachPin(PIN_RPWM, CH_RPWM);
  ledcAttachPin(PIN_LPWM, CH_LPWM);
#endif
}

void tulisMotor(uint8_t dutyR, uint8_t dutyL) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_RPWM, dutyR);
  ledcWrite(PIN_LPWM, dutyL);
#else
  ledcWrite(CH_RPWM, dutyR);
  ledcWrite(CH_LPWM, dutyL);
#endif
}

void motorBerhenti() {
  tulisMotor(0, 0);
}

// maju = true  -> RPWM aktif (jemuran keluar)
// maju = false -> LPWM aktif (jemuran masuk)
void jalankanMotor(bool maju, float durasiDetik) {
  unsigned long durasiMs = detikKeMs(durasiDetik);
  if (durasiMs == 0) return;

  uint8_t duty = (uint8_t)constrain(kecepatanMotor, 0, 255);

  Serial.printf("[MOTOR] %s, kecepatan %d, %.2f detik\n",
                maju ? "MAJU" : "MUNDUR", duty, durasiDetik);

  // tampilan LCD
  lcd.clear();
  tulisIkon(0, 0, IKON_BAJU);
  tulisIkon(1, 0, maju ? PANAH_KANAN : PANAH_KIRI);
  tulisTeks(2, 0, maju ? " Keluar" : " Masuk", 8);

  // gerakkan motor (jangan pernah dua-duanya aktif bersamaan)
  motorBerhenti();
  if (maju) tulisMotor(duty, 0);
  else      tulisMotor(0, duty);

  unsigned long mulai     = millis();
  unsigned long waktuLcd  = 0;
  bool          lcdPertama = true;
  char buf[8];

  while (true) {
    unsigned long lewat = millis() - mulai;
    if (lewat >= durasiMs) break;

    if (lcdPertama || millis() - waktuLcd >= 150) {
      lcdPertama = false;
      waktuLcd = millis();

      float sisa = (durasiMs - lewat) / 1000.0f;
      snprintf(buf, sizeof(buf), "%5.1fs", sisa);
      tulisTeks(10, 0, buf, 6);

      int persen = (int)(lewat * 100UL / durasiMs);
      gambarBar(0, 1, 12, persen);
      snprintf(buf, sizeof(buf), "%3d%%", persen);
      tulisTeks(12, 1, buf, 4);
    }
    delay(5);
  }

  motorBerhenti();
  tulisTeks(10, 0, "  0.0s", 6);
  gambarBar(0, 1, 12, 100);
  tulisTeks(12, 1, "100%", 4);
  Serial.println(F("[MOTOR] STOP"));
}

// ============================================================
//  Servo pintu (gerak bertahap +1 derajat, dua servo bersamaan)
// ============================================================
void gambarSudutServo() {
  char buf[17];
  snprintf(buf, sizeof(buf), "Atas%3d%c Bwh%3d%c",
           posAtas, (char)SIMBOL_DERAJAT, posBawah, (char)SIMBOL_DERAJAT);
  tulisTeks(0, 1, buf, 16);
}

void gerakPintu(int targetAtas, int targetBawah, bool menutup) {
  targetAtas  = constrain(targetAtas, 0, 180);
  targetBawah = constrain(targetBawah, 0, 180);

  int total = max(abs(targetAtas - posAtas), abs(targetBawah - posBawah));
  if (total == 0) return;

  Serial.printf("[PINTU] %s: atas %d->%d, bawah %d->%d\n",
                menutup ? "MENUTUP" : "MEMBUKA",
                posAtas, targetAtas, posBawah, targetBawah);

  lcd.clear();
  tulisIkon(0, 0, IKON_RUMAH);
  tulisTeks(1, 0, menutup ? "Tutup" : "Buka", 6);
  gambarBar(7, 0, 9, 0);
  gambarSudutServo();

  int           langkah  = 0;
  unsigned long waktuLcd = millis();

  while (posAtas != targetAtas || posBawah != targetBawah) {
    unsigned long mulaiLangkah = millis();

    if (posAtas < targetAtas)        posAtas++;
    else if (posAtas > targetAtas)   posAtas--;
    if (posBawah < targetBawah)      posBawah++;
    else if (posBawah > targetBawah) posBawah--;

    servoAtas.write(posAtas);
    servoBawah.write(posBawah);
    langkah++;

    // LCD di-update tiap 120 ms saja supaya gerak servo tetap halus
    if (millis() - waktuLcd >= 120) {
      waktuLcd = millis();
      gambarBar(7, 0, 9, langkah * 100 / total);
      gambarSudutServo();
    }

    // tunggu sisa waktu langkah (waktu tulis LCD ikut dihitung)
    unsigned long dipakai = millis() - mulaiLangkah;
    if (dipakai < (unsigned long)kecepatanServo) {
      delay(kecepatanServo - dipakai);
    }
  }

  gambarBar(7, 0, 9, 100);
  gambarSudutServo();
  Serial.println(menutup ? F("[PINTU] TERTUTUP") : F("[PINTU] TERBUKA"));
}

// ============================================================
//  Urutan saat HUJAN
// ============================================================
void prosesHujan() {
  Serial.println(F("\n===== HUJAN TERDETEKSI ====="));

  // 1. peringatan
  lcd.clear();
  tulisIkon(0, 0, IKON_HUJAN);
  tulisTeks(1, 0, " HUJAN TURUN!", 15);
  tulisTeks(0, 1, "Angkat jemuran..", 16);
  kedipLayar(3);
  jeda();

  // 2. motor mundur -> jemuran masuk
  jalankanMotor(false, lamaMundur);
  jeda();

  // 3. pintu menutup pelan-pelan
  gerakPintu(servoAtasTutup, servoBawahTutup, true);
  jeda();

  // 4. pintu sudah tertutup -> kipas nyala
  kipas(true);
  waktuMulaiKipas = millis();
  jemuranDiDalam  = true;

  lcd.clear();
  tulisTeks(1, 0, " Kipas NYALA!", 15);
  tulisTeks(0, 1, "Jemuran aman ;)", 16);
  for (uint8_t i = 0; i < 10; i++) {
    tulisIkon(0, 0, (i & 1) ? IKON_KIPAS_B : IKON_KIPAS_A);
    delay(150);
  }
}

// ============================================================
//  Urutan saat REDA
// ============================================================
void prosesReda() {
  Serial.println(F("\n===== HUJAN REDA ====="));

  // 1. pengumuman
  lcd.clear();
  tulisIkon(0, 0, IKON_MATAHARI_A);
  tulisTeks(1, 0, " HUJAN REDA!", 15);
  tulisTeks(0, 1, "Jemur lagi yuk!", 16);
  kedipLayar(2);
  jeda();

  // 2. pintu membuka pelan-pelan
  gerakPintu(servoAtasBuka, servoBawahBuka, false);
  jeda();

  // 3. motor maju -> jemuran keluar
  jalankanMotor(true, lamaMaju);
  jeda();

  // 4. kipas berhenti
  kipas(false);
  jemuranDiDalam  = false;
  waktuMulaiJemur = millis();

  lcd.clear();
  tulisTeks(1, 0, " Kipas mati", 15);
  tulisTeks(0, 1, "Selamat jemur!", 16);
  for (uint8_t i = 0; i < 10; i++) {
    tulisIkon(0, 0, (i & 1) ? IKON_MATAHARI_B : IKON_MATAHARI_A);
    delay(150);
  }
}

// ============================================================
//  Logika deteksi (dengan histeresis + waktu konfirmasi)
// ============================================================
void cekKondisiHujan() {
  bool  pemicu;
  float lamaKonfirmasi;

  if (!jemuranDiDalam) {
    pemicu         = (nilaiSensor < batasHujan);   // lagi di luar, tunggu hujan
    lamaKonfirmasi = konfirmasiHujan;
  } else {
    pemicu         = (nilaiSensor > batasReda);    // lagi di dalam, tunggu reda
    lamaKonfirmasi = konfirmasiReda;
  }

  if (!pemicu) {
    sedangCek = false;
    return;
  }

  if (!sedangCek) {
    sedangCek     = true;
    waktuMulaiCek = millis();
  }

  if (millis() - waktuMulaiCek >= detikKeMs(lamaKonfirmasi)) {
    sedangCek = false;
    if (jemuranDiDalam) prosesReda();
    else                prosesHujan();

    // reset tampilan setelah urutan selesai
    halaman           = 0;
    layarTerakhir     = 255;
    waktuGantiHalaman = millis();
  }
}

// ============================================================
//  Tampilan LCD saat diam (tidak ada gerakan)
// ============================================================
void gambarLevelAir(uint8_t baris) {
  char buf[6];
  int p = persenBasah(nilaiSensor);
  tulisIkon(0, baris, IKON_TETES);
  gambarBar(1, baris, 11, p);
  snprintf(buf, sizeof(buf), "%3d%%", p);
  tulisTeks(12, baris, buf, 4);
}

void gambarHalamanSensor() {
  char buf[17];
  snprintf(buf, sizeof(buf), "ADC hujan: %4d", nilaiSensor);
  tulisTeks(0, 0, buf, 16);

  snprintf(buf, sizeof(buf), "H<%d R>%d", batasHujan, batasReda);
  tulisTeks(0, 1, buf, 15);

  uint8_t ikon;
  if (nilaiSensor < batasHujan)     ikon = IKON_TETES;
  else if (nilaiSensor > batasReda) ikon = IKON_MATAHARI_A;
  else                              ikon = (uint8_t)'~';
  tulisIkon(15, 1, ikon);
}

void gambarLayarCek() {
  float lama    = jemuranDiDalam ? konfirmasiReda : konfirmasiHujan;
  unsigned long lamaMs = detikKeMs(lama);
  unsigned long lewat  = millis() - waktuMulaiCek;
  if (lewat > lamaMs) lewat = lamaMs;

  if (!jemuranDiDalam) {
    tulisIkon(0, 0, (frame & 1) ? IKON_TETES : (uint8_t)' ');
    tulisTeks(1, 0, " Ada air? cek..", 15);
  } else {
    tulisIkon(0, 0, (frame & 1) ? IKON_MATAHARI_A : IKON_MATAHARI_B);
    tulisTeks(1, 0, " Mulai reda?..", 15);
  }

  int persen = (lamaMs == 0) ? 100 : (int)(lewat * 100UL / lamaMs);
  gambarBar(0, 1, 11, persen);

  char buf[8];
  snprintf(buf, sizeof(buf), "%4.1fs", (lamaMs - lewat) / 1000.0f);
  tulisTeks(11, 1, buf, 5);
}

void gambarHalamanLuar() {
  char buf[17];
  char wkt[9];

  switch (halaman) {
    case 0:   // cuaca + level air
      tulisIkon(0, 0, ((frame / 2) & 1) ? IKON_MATAHARI_B : IKON_MATAHARI_A);
      tulisTeks(1, 0, " Cerah", 8);
      tulisIkon(9, 0, IKON_BAJU);
      tulisTeks(10, 0, " Luar", 6);
      gambarLevelAir(1);
      break;

    case 1:   // lama dijemur
      tulisIkon(0, 0, IKON_BAJU);
      tulisTeks(1, 0, " Lama dijemur", 15);
      formatWaktu(millis() - waktuMulaiJemur, wkt, sizeof(wkt));
      snprintf(buf, sizeof(buf), "    %s", wkt);
      tulisTeks(0, 1, buf, 16);
      break;

    default:  // kalibrasi sensor
      gambarHalamanSensor();
      break;
  }
}

void gambarHalamanDalam() {
  char buf[17];
  char wkt[9];

  switch (halaman) {
    case 0:   // animasi hujan + kipas
      tulisIkon(0, 0, IKON_HUJAN);
      tulisTeks(1, 0, " Hujan", 6);
      lcd.setCursor(7, 0);
      for (uint8_t c = 7; c < 16; c++) {
        uint8_t ch = (random(100) < 35) ? IKON_TETES : (uint8_t)' ';
        lcd.write(ch);
      }
      tulisIkon(0, 1, (frame & 1) ? IKON_KIPAS_B : IKON_KIPAS_A);
      formatWaktu(millis() - waktuMulaiKipas, wkt, sizeof(wkt));
      snprintf(buf, sizeof(buf), " Kipas %s", wkt);
      tulisTeks(1, 1, buf, 15);
      break;

    case 1:   // jemuran aman + level air
      tulisIkon(0, 0, IKON_RUMAH);
      tulisTeks(1, 0, " Jemuran aman", 15);
      gambarLevelAir(1);
      break;

    default:  // kalibrasi sensor
      gambarHalamanSensor();
      break;
  }
}

void updateLCD() {
  unsigned long sekarang = millis();

  // ganti halaman otomatis (tidak saat sedang cek)
  if (!sedangCek && sekarang - waktuGantiHalaman >= detikKeMs(lamaHalamanLCD)) {
    waktuGantiHalaman = sekarang;
    halaman = (halaman + 1) % 3;
  }

  uint8_t layar = sedangCek ? 100 : halaman;
  bool    paksa = false;
  if (layar != layarTerakhir) {
    lcd.clear();
    layarTerakhir = layar;
    paksa = true;
  }

  if (!paksa && sekarang - waktuAnimasi < 300) return;
  waktuAnimasi = sekarang;
  frame++;

  if (sedangCek)           gambarLayarCek();
  else if (jemuranDiDalam) gambarHalamanDalam();
  else                     gambarHalamanLuar();
}

// ============================================================
//  Splash screen
// ============================================================
void tampilkanSplash() {
  lcd.clear();
  tulisIkon(0, 0, IKON_BAJU);
  tulisTeks(1, 0, "JEMURAN CERDAS", 14);
  tulisIkon(15, 0, IKON_MATAHARI_A);

  // baju "berjalan" di tali jemuran
  for (uint8_t i = 0; i < 16; i++) {
    if (i > 0) {
      lcd.setCursor(i - 1, 1);
      lcd.write((uint8_t)'-');
    }
    tulisIkon(i, 1, IKON_BAJU);
    tulisIkon(15, 0, (i & 1) ? IKON_MATAHARI_B : IKON_MATAHARI_A);
    delay(90);
  }
  delay(300);
  tulisTeks(0, 1, "  Sistem SIAP!", 16);
  delay(1200);
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  // kipas & motor dimatikan paling awal
  pinMode(PIN_FAN, OUTPUT);
  digitalWrite(PIN_FAN, FAN_AKTIF_HIGH ? LOW : HIGH);
  setupMotorPWM();
  motorBerhenti();

  Serial.begin(115200);
  delay(200);
  Serial.println(F("\n=== JEMURAN CERDAS ==="));
  Serial.printf("Motor: kecepatan %d, mundur %.2fs, maju %.2fs\n",
                kecepatanMotor, lamaMundur, lamaMaju);
  Serial.printf("Servo atas : buka %d, tutup %d\n", servoAtasBuka, servoAtasTutup);
  Serial.printf("Servo bawah: buka %d, tutup %d\n", servoBawahBuka, servoBawahTutup);
  Serial.printf("Kecepatan servo: %d ms/derajat\n", kecepatanServo);
  Serial.printf("Batas hujan < %d, batas reda > %d\n", batasHujan, batasReda);

  pinMode(PIN_SENSOR_HUJAN, INPUT);

  // LCD
  Wire.begin(PIN_SDA, PIN_SCL);
  lcd.init();
  lcd.backlight();
  lcd.createChar(IKON_MATAHARI_A, bmpMatahariA);
  lcd.createChar(IKON_HUJAN,      bmpHujan);
  lcd.createChar(IKON_TETES,      bmpTetes);
  lcd.createChar(IKON_BAJU,       bmpBaju);
  lcd.createChar(IKON_KIPAS_A,    bmpKipasA);
  lcd.createChar(IKON_KIPAS_B,    bmpKipasB);
  lcd.createChar(IKON_RUMAH,      bmpRumah);
  lcd.createChar(IKON_MATAHARI_B, bmpMatahariB);

  // Servo -> posisi awal (BUKA)
  ESP32PWM::allocateTimer(0);
  servoAtas.setPeriodHertz(50);
  servoBawah.setPeriodHertz(50);
  servoAtas.attach(PIN_SERVO_ATAS, SERVO_MIN_US, SERVO_MAX_US);
  servoBawah.attach(PIN_SERVO_BAWAH, SERVO_MIN_US, SERVO_MAX_US);
  posAtas  = constrain(servoAtasBuka, 0, 180);
  posBawah = constrain(servoBawahBuka, 0, 180);
  servoAtas.write(posAtas);
  servoBawah.write(posBawah);

  tampilkanSplash();

  jemuranDiDalam    = false;
  waktuMulaiJemur   = millis();
  waktuGantiHalaman = millis();
  layarTerakhir     = 255;
  nilaiSensor       = bacaSensorHujan();
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  unsigned long sekarang = millis();

  // baca sensor tiap 100 ms
  if (sekarang - waktuBacaSensor >= 100) {
    waktuBacaSensor = sekarang;
    nilaiSensor = bacaSensorHujan();
    cekKondisiHujan();
  }

  updateLCD();

  // log ke Serial Monitor tiap 1 detik (buat kalibrasi)
  if (millis() - waktuLog >= 1000) {
    waktuLog = millis();
    Serial.printf("ADC: %4d | basah: %3d%% | jemuran: %s | kipas: %s%s\n",
                  nilaiSensor, persenBasah(nilaiSensor),
                  jemuranDiDalam ? "DALAM" : "LUAR",
                  jemuranDiDalam ? "ON" : "OFF",
                  sedangCek ? " | (cek...)" : "");
  }
}
