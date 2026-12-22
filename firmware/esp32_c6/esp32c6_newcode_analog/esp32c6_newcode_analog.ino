#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include <strings.h>

// --- Pinout ESP32-C6-WROOM-1 ---
#define INA_I2C_SDA_PIN        6     // INA226 (0x40)
#define INA_I2C_SCL_PIN        7
#define UART_LORA_TX_PIN       11    // STM32 PA3 (RX)
#define UART_LORA_RX_PIN       10    // STM32 PA2 (TX)
#define UART_LORA_BAUD         115200
#define ANALOG_GAS_ADC_PIN     2     // Pin fisik 27 = GPIO 2 (ADC1_CH2, maks 3.3V)
#define BUZZER_EN_PIN          18
#define RGB_R_PIN              19
#define RGB_G_PIN              20
#define RGB_B_PIN              0

// --- Pilih Sensor & Metode PPM ---
#define ANALOG_MODE_H2S        5     // SEN0568 (0.5-50 ppm)
#define ANALOG_MODE_CH4        6     // MEMS CH4 (1-10000 ppm)
#define ANALOG_MODE_LPG        7     // MQ-5 LPG
#define ACTIVE_ANALOG_SENSOR   ANALOG_MODE_H2S

#define CAL_MODE_RS_R0_POW     1     // PPM = CURVE_A * (Rs/R0)^CURVE_B
#define CAL_MODE_RS_R0_LOG     2     // log10(PPM) = (log10(Rs/R0) - LOG_B) / LOG_M
#define CAL_MODE_ZERO_DELTA_V  3     // PPM = LIN_SLOPE * (Vout - V0) + LIN_OFFSET
#define CAL_MODE               CAL_MODE_RS_R0_POW
#define FORCE_CAL_ON_BOOT      false // true = kalibrasi ulang tiap boot

// --- Parameter Kurva (ganti nilai placeholder sesuai datasheet/chamber) ---
#if (ACTIVE_ANALOG_SENSOR == ANALOG_MODE_H2S)
  #define SENSOR_NAME          "H2S"
  #define SENSOR_VC_V          3.3f
  #define V_DIVIDER_RATIO      1.0f    // (R1+R2)/R2 jika pakai pembagi tegangan
  #define SENSOR_RL_OHM        10000.0f
  #define CLEAN_AIR_RATIO      1.0f    // placeholder
  #define CURVE_A              1.0f    // placeholder
  #define CURVE_B              -1.0f   // placeholder
  #define LOG_M                -1.0f   // placeholder
  #define LOG_B                0.0f    // placeholder
  #define LIN_SLOPE            10.0f   // ppm/V (placeholder)
  #define LIN_OFFSET           0.0f
  #define ZERO_DEADBAND_V      0.01f
  #define PPM_MAX_CLAMP        50.0f
  #define PPM_SCALE            100.0f  // val1 = ppm * 100 (resolusi 0.01)

#elif (ACTIVE_ANALOG_SENSOR == ANALOG_MODE_CH4)
  #define SENSOR_NAME          "CH4"
  #define SENSOR_VC_V          3.3f
  #define V_DIVIDER_RATIO      1.0f
  #define SENSOR_RL_OHM        10000.0f
  #define CLEAN_AIR_RATIO      1.0f    // placeholder
  #define CURVE_A              1.0f    // placeholder
  #define CURVE_B              -1.0f   // placeholder
  #define LOG_M                -1.0f   // placeholder
  #define LOG_B                0.0f    // placeholder
  #define LIN_SLOPE            1000.0f // ppm/V (placeholder)
  #define LIN_OFFSET           0.0f
  #define ZERO_DEADBAND_V      0.01f
  #define PPM_MAX_CLAMP        10000.0f
  #define PPM_SCALE            1.0f    // val1 = ppm bulat (hindari overflow int16)

#elif (ACTIVE_ANALOG_SENSOR == ANALOG_MODE_LPG)
  #define SENSOR_NAME          "LPG"
  #define SENSOR_VC_V          5.0f    // MQ-5 5V: wajib pembagi tegangan ke ADC
  #define V_DIVIDER_RATIO      1.6667f // contoh R1=10k, R2=15k
  #define SENSOR_RL_OHM        20000.0f
  #define CLEAN_AIR_RATIO      1.0f    // placeholder
  #define CURVE_A              1.0f    // placeholder
  #define CURVE_B              -1.0f   // placeholder
  #define LOG_M                -1.0f   // placeholder
  #define LOG_B                0.0f    // placeholder
  #define LIN_SLOPE            1000.0f // ppm/V (placeholder)
  #define LIN_OFFSET           0.0f
  #define ZERO_DEADBAND_V      0.01f
  #define PPM_MAX_CLAMP        10000.0f
  #define PPM_SCALE            1.0f
#else
  #error "ACTIVE_ANALOG_SENSOR tidak valid!"
#endif

// --- Sampling, Protokol 12-Byte, & Interval ---
#define CAL_SAMPLES            100
#define CAL_SAMPLE_DELAY_MS    10
#define READ_SAMPLES           32
#define ADC_NOISE_THRESHOLD    250     // batas p-p raw (tolak pin mengambang)
#define INA226_I2C_ADDR        0x40
#define INA226_SHUNT_OHMS      0.10f   // shunt R100
#define FRAME_HEADER_0         0xAA
#define FRAME_HEADER_1         0x55
#define PAYLOAD_SIZE           9
#define READ_INTERVAL_MS       30000UL // sinkron STM32 (5000UL saat uji cepat)

struct CalKeys { char ok[12], v0[12], r0[12]; };

Preferences prefs;
bool  ina226Ready = false, gCalValid = false;
float gV0 = 0.0f, gR0 = 0.0f;
unsigned long lastCycleMs = 0;

// --- I2C, CRC-8, & INA226 ---
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool i2cRead16(uint8_t addr, uint8_t reg, uint16_t &out) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(addr, (size_t)2) != 2) return false;
  out = ((uint16_t)Wire.read() << 8) | Wire.read();
  return true;
}

void restoreWire() {
  Wire.end();
  delay(5);
  Wire.begin(INA_I2C_SDA_PIN, INA_I2C_SCL_PIN);
  Wire.setTimeOut(50);
}

uint8_t calcCrc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0x00;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

bool initINA226() {
  if (!i2cPresent(INA226_I2C_ADDR)) return false;
  Wire.beginTransmission(INA226_I2C_ADDR);
  Wire.write(0x00); Wire.write(0x45); Wire.write(0x27);
  return Wire.endTransmission() == 0;
}

bool readINA226(float &vBusV, float &iBusMa) {
  if (!i2cPresent(INA226_I2C_ADDR)) { ina226Ready = false; return false; }
  uint16_t rawBus = 0, rawShunt = 0;
  if (!i2cRead16(INA226_I2C_ADDR, 0x02, rawBus) || !i2cRead16(INA226_I2C_ADDR, 0x01, rawShunt)) return false;
  vBusV  = rawBus * 0.00125f;
  iBusMa = ((int16_t)rawShunt * 0.0025f) / INA226_SHUNT_OHMS;
  return true;
}

// --- ADC, Resistansi, & Kalibrasi NVS ---
bool readAnalogAvg(uint16_t n, uint16_t delayMs, int16_t &rawOut, float &vAdcOut, float &vSenOut) {
  uint32_t sumRaw = 0, sumMv = 0;
  uint16_t minRaw = 4095, maxRaw = 0;
  for (uint16_t i = 0; i < n; i++) {
    uint16_t r = (uint16_t)analogRead(ANALOG_GAS_ADC_PIN);
    sumRaw += r;
    sumMv  += (uint32_t)analogReadMilliVolts(ANALOG_GAS_ADC_PIN);
    if (r < minRaw) minRaw = r;
    if (r > maxRaw) maxRaw = r;
    if (delayMs) delay(delayMs); else delayMicroseconds(200);
  }
  if ((maxRaw - minRaw) > ADC_NOISE_THRESHOLD) return false;
  rawOut  = (int16_t)(sumRaw / n);
  vAdcOut = (sumMv / (float)n) / 1000.0f;
  vSenOut = vAdcOut * V_DIVIDER_RATIO;
  return true;
}

float calcRs(float vSen) {
  if (vSen <= 0.005f || vSen >= SENSOR_VC_V - 0.005f) return -1.0f;
  return SENSOR_RL_OHM * ((SENSOR_VC_V / vSen) - 1.0f);
}

CalKeys makeCalKeys() {
  CalKeys k;
  snprintf(k.ok, sizeof(k.ok), "ok_id%u", ACTIVE_ANALOG_SENSOR);
  snprintf(k.v0, sizeof(k.v0), "v0_id%u", ACTIVE_ANALOG_SENSOR);
  snprintf(k.r0, sizeof(k.r0), "r0_id%u", ACTIVE_ANALOG_SENSOR);
  return k;
}

bool loadCal() {
  CalKeys k = makeCalKeys();
  if (!prefs.begin("gas_cal", true)) return false;
  bool valid = prefs.getBool(k.ok, false);
  float v0 = prefs.getFloat(k.v0, 0.0f);
  float r0 = prefs.getFloat(k.r0, 0.0f);
  prefs.end();
  if (!valid || !isfinite(v0) || v0 <= 0.005f) return false;
  if (CAL_MODE != CAL_MODE_ZERO_DELTA_V && (!isfinite(r0) || r0 <= 0.0f)) return false;
  gV0 = v0; gR0 = r0; gCalValid = true;
  return true;
}

void saveCal(float v0, float r0) {
  CalKeys k = makeCalKeys();
  if (!prefs.begin("gas_cal", false)) return;
  prefs.putFloat(k.v0, v0);
  prefs.putFloat(k.r0, r0);
  prefs.putBool(k.ok, true);
  prefs.end();
}

void clearCal() {
  CalKeys k = makeCalKeys();
  if (prefs.begin("gas_cal", false)) {
    prefs.remove(k.ok); prefs.remove(k.v0); prefs.remove(k.r0);
    prefs.end();
  }
  gCalValid = false; gV0 = 0.0f; gR0 = 0.0f;
  Serial.printf("[CAL] NVS %s dihapus.\n", SENSOR_NAME);
}

bool runZeroCal() {
  Serial.printf("[CAL] Kalibrasi nol %s (%u sampel udara bersih)...\n", SENSOR_NAME, CAL_SAMPLES);
  Serial.flush();
  int16_t raw = 0; float vAdc = 0.0f, vSen = 0.0f;
  if (!readAnalogAvg(CAL_SAMPLES, CAL_SAMPLE_DELAY_MS, raw, vAdc, vSen)) {
    Serial.println("[CAL] GAGAL: noise tinggi / pin 27 mengambang.");
    return false;
  }
  float rsAir = calcRs(vSen);
  if (CAL_MODE != CAL_MODE_ZERO_DELTA_V && rsAir <= 0.0f) {
    Serial.printf("[CAL] GAGAL: Vout=%.3fV di luar rentang (Vc=%.2fV).\n", vSen, SENSOR_VC_V);
    return false;
  }
  gV0 = vSen;
  gR0 = (rsAir > 0.0f) ? (rsAir / CLEAN_AIR_RATIO) : 0.0f;
  gCalValid = true;
  saveCal(gV0, gR0);
  Serial.printf("[CAL] OK | raw=%d | V0=%.3fV | Rs_air=%.1f | R0=%.1f Ohm\n", raw, gV0, rsAir, gR0);
  Serial.flush();
  return true;
}

float calcPpm(float vSen, float &rs, float &ratio) {
  rs = calcRs(vSen);
  ratio = -1.0f;
  if (!gCalValid) return -1.0f;

  float ppm = -1.0f;
#if (CAL_MODE == CAL_MODE_RS_R0_POW)
  if (rs <= 0.0f || gR0 <= 0.0f) return -1.0f;
  ratio = rs / gR0;
  ppm = CURVE_A * powf(ratio, CURVE_B);
#elif (CAL_MODE == CAL_MODE_RS_R0_LOG)
  if (rs <= 0.0f || gR0 <= 0.0f || fabsf(LOG_M) < 1e-6f) return -1.0f;
  ratio = rs / gR0;
  ppm = powf(10.0f, (log10f(ratio) - LOG_B) / LOG_M);
#elif (CAL_MODE == CAL_MODE_ZERO_DELTA_V)
  if (rs > 0.0f && gR0 > 0.0f) ratio = rs / gR0;
  float dv = vSen - gV0;
  ppm = (fabsf(dv) < ZERO_DEADBAND_V) ? 0.0f : (LIN_SLOPE * dv + LIN_OFFSET);
#endif
  if (!isfinite(ppm)) return -1.0f;
  return (ppm < 0.0f) ? 0.0f : (ppm > PPM_MAX_CLAMP ? PPM_MAX_CLAMP : ppm);
}

int16_t packPpm(float ppm) {
  long v = lroundf(ppm * PPM_SCALE);
  return (int16_t)(v < 0 ? 0 : (v > 32767 ? 32767 : v));
}

// --- Frame UART 12-Byte & Perintah Serial ---
void sendFrame(uint8_t id, int16_t val1, uint16_t val2, float vBusV, float iBusMa, float ppm) {
  uint8_t frame[12] = {FRAME_HEADER_0, FRAME_HEADER_1, id};
  uint8_t *p = &frame[2];
  uint16_t u1 = (uint16_t)val1;
  uint16_t vB = (uint16_t)lroundf(vBusV * 100.0f);
  uint16_t uI = (uint16_t)(int16_t)lroundf(iBusMa * 10.0f);

  p[1] = u1 >> 8;   p[2] = u1 & 0xFF;
  p[3] = val2 >> 8; p[4] = val2 & 0xFF;
  p[5] = vB >> 8;   p[6] = vB & 0xFF;
  p[7] = uI >> 8;   p[8] = uI & 0xFF;
  frame[11] = calcCrc8(p, PAYLOAD_SIZE);

  Serial1.write(frame, sizeof(frame));
  Serial.printf("[TX] ID=%u | %.2f ppm (v1=%d) | Vout=%.2fV | Vbus=%.2fV | Ibus=%.1fmA | ",
                id, ppm, val1, val2 / 100.0f, vBusV, iBusMa);
  for (uint8_t b : frame) Serial.printf("%02X ", b);
  Serial.println();
}

void handleSerialCmd() {
  static char buf[16];
  static uint8_t idx = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { if (idx < sizeof(buf) - 1) buf[idx++] = c; continue; }
    buf[idx] = '\0'; idx = 0;
    if (!strcasecmp(buf, "CAL")) runZeroCal();
    else if (!strcasecmp(buf, "CLEAR")) clearCal();
    else if (!strcasecmp(buf, "SHOW"))
      Serial.printf("[CAL] %s | %s (ID=%u) | V0=%.3fV | R0=%.1f Ohm | Div=%.4f | Vc=%.2fV\n",
                    gCalValid ? "VALID" : "KOSONG", SENSOR_NAME, ACTIVE_ANALOG_SENSOR,
                    gV0, gR0, V_DIVIDER_RATIO, SENSOR_VC_V);
  }
}

// --- Setup & Loop ---
void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3500UL) delay(10); // tunggu USB CDC
  delay(300);

  Serial.println("\n[1] GPIO..."); Serial.flush();
  const uint8_t outPins[] = {BUZZER_EN_PIN, RGB_R_PIN, RGB_G_PIN, RGB_B_PIN};
  for (uint8_t p : outPins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  Serial.printf("[2] Serial1 (RX=%d, TX=%d)...\n", UART_LORA_RX_PIN, UART_LORA_TX_PIN); Serial.flush();
  Serial1.begin(UART_LORA_BAUD, SERIAL_8N1, UART_LORA_RX_PIN, UART_LORA_TX_PIN);

  Serial.printf("[3] ADC1 GPIO %d (%s)...\n", ANALOG_GAS_ADC_PIN, SENSOR_NAME); Serial.flush();
  analogReadResolution(12);
  analogSetPinAttenuation(ANALOG_GAS_ADC_PIN, ADC_11db);

  Serial.printf("[4] Wire (SDA=%d, SCL=%d)...\n", INA_I2C_SDA_PIN, INA_I2C_SCL_PIN); Serial.flush();
  Wire.begin(INA_I2C_SDA_PIN, INA_I2C_SCL_PIN);
  Wire.setTimeOut(50);

  Serial.println("[5] INA226 & NVS..."); Serial.flush();
  ina226Ready = initINA226();
  if (!FORCE_CAL_ON_BOOT && loadCal())
    Serial.printf("[CAL] NVS OK | V0=%.3fV | R0=%.1f Ohm\n", gV0, gR0);
  else
    runZeroCal();

  Serial.printf("[6] Siap | %s (ID=%d) | CAL_MODE=%d | x%.0f | INA226=%s | %lums | Cmd: CAL/SHOW/CLEAR\n",
                SENSOR_NAME, ACTIVE_ANALOG_SENSOR, CAL_MODE, PPM_SCALE,
                ina226Ready ? "OK" : "NO", READ_INTERVAL_MS);
#if (CAL_MODE == CAL_MODE_RS_R0_POW)
  if (CURVE_A == 1.0f && CURVE_B == -1.0f && CLEAN_AIR_RATIO == 1.0f)
    Serial.println("[WARN] Konstanta POW masih placeholder.");
#elif (CAL_MODE == CAL_MODE_RS_R0_LOG)
  if (LOG_M == -1.0f && LOG_B == 0.0f && CLEAN_AIR_RATIO == 1.0f)
    Serial.println("[WARN] Konstanta LOG masih placeholder.");
#endif
  Serial.flush();
}

void loop() {
  handleSerialCmd();
  unsigned long now = millis();
  if (now - lastCycleMs < READ_INTERVAL_MS) return;
  lastCycleMs = now;

  if (!ina226Ready) ina226Ready = initINA226();
  float vBusV = 0.0f, iBusMa = 0.0f;
  if (ina226Ready && !readINA226(vBusV, iBusMa)) restoreWire();

  if (ina226Ready) Serial.printf("[INA226] %.2fV | %.1fmA\n", vBusV, iBusMa);
  if (!gCalValid) { Serial.println("[WARN] Belum terkalibrasi (ketik CAL)."); return; }

  int16_t raw = 0; float vAdc = 0.0f, vSen = 0.0f;
  if (!readAnalogAvg(READ_SAMPLES, 0, raw, vAdc, vSen)) {
    Serial.printf("[%s] Skip: noise / pin mengambang\n", SENSOR_NAME);
    return;
  }

  float rs = -1.0f, ratio = -1.0f, ppm = calcPpm(vSen, rs, ratio);
  if (ppm < 0.0f) {
    Serial.printf("[%s] Gagal PPM (Vout=%.3fV, Rs=%.1f)\n", SENSOR_NAME, vSen, rs);
    return;
  }

  Serial.printf("[%s] Vadc=%.3fV | Vout=%.3fV | Rs=%.1f | Rs/R0=%.3f | %.2f ppm\n",
                SENSOR_NAME, vAdc, vSen, rs, ratio, ppm);
  sendFrame(ACTIVE_ANALOG_SENSOR, packPpm(ppm), (uint16_t)lroundf(vSen * 100.0f), vBusV, iBusMa, ppm);
}
