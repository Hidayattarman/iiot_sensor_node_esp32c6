#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

#define INA_I2C_SDA_PIN       6     // Bus I2C Daya -> INA226 (0x40)
#define INA_I2C_SCL_PIN       7
 #define UART_SENSOR_RX_PIN    4    // RX ESP32 <- TX PMS7003T [0x42/0x4D] atau MH-Z19B [0xFF/0x86]
#define UART_SENSOR_TX_PIN    5     // TX ESP32 -> RX PMS7003T atau MH-Z19B
#define UART_SENSOR_BAUD      9600
#define UART_LORA_TX_PIN      11    // STM32WLE5 PA3 (USART2_RX)
#define UART_LORA_RX_PIN      10    // STM32WLE5 PA2 (USART2_TX)
#define UART_LORA_BAUD        115200
#define BUZZER_EN_PIN         18
#define RGB_R_PIN             19
#define RGB_G_PIN             20
#define RGB_B_PIN             0

// ============================================================================
// KONFIGURASI PROTOKOL & INTERVAL
// ============================================================================
#define INA226_I2C_ADDR       0x40
#define INA226_SHUNT_OHMS     0.10f // Resistor shunt R100 (0.1 Ohm)
#define FRAME_HEADER_0        0xAA
#define FRAME_HEADER_1        0x55
#define PAYLOAD_SIZE          9

// 30 detik sinkron dengan APP_TX_DUTYCYCLE STM32 (ubah ke 5000UL saat uji cepat)
#define READ_INTERVAL_MS      30000UL
#define PMS_TIMEOUT_MS        10000UL

enum SensorId : uint8_t {
  SENSOR_ID_PMS7003T = 3,  // val1 = PM2.5 (ug/m3), val2 = PM10 (ug/m3)
  SENSOR_ID_CO2      = 4   // val1 = CO2 (ppm),     val2 = 0
};

bool ina226Ready = false;

uint16_t latestPm25    = 0;
uint16_t latestPm10    = 0;
float    latestPmsTemp = 0.0f;
float    latestPmsHum  = 0.0f;
unsigned long lastPmsMs   = 0;
unsigned long lastCycleMs = 0;

// ============================================================================
// UTILITAS I2C & CRC-8
// ============================================================================
bool i2cDevicePresent(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return (bus.endTransmission() == 0);
}

void restoreInaI2cBus() {
  Wire1.end();
  delay(5);
  Wire1.begin(INA_I2C_SDA_PIN, INA_I2C_SCL_PIN);
  Wire1.setTimeOut(50);
}

// CRC-8 Frame UART ke STM32WLE5 (Polinomial 0x07, Init 0x00)
uint8_t calcFrameCrc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0x00;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// ============================================================================
// DRIVER INA226 (BUS WIRE1: GPIO 6 / 7)
// ============================================================================
bool initINA226() {
  if (!i2cDevicePresent(Wire1, INA226_I2C_ADDR)) return false;
  Wire1.beginTransmission(INA226_I2C_ADDR);
  Wire1.write(0x00);
  Wire1.write(0x45);
  Wire1.write(0x27);
  return (Wire1.endTransmission() == 0);
}

bool readINA226(float &vBusV, float &iBusMa) {
  if (!i2cDevicePresent(Wire1, INA226_I2C_ADDR)) {
    ina226Ready = false;
    return false;
  }

  Wire1.beginTransmission(INA226_I2C_ADDR);
  Wire1.write(0x02);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)INA226_I2C_ADDR, (size_t)2) != 2) return false;
  uint16_t rawBus = ((uint16_t)Wire1.read() << 8) | Wire1.read();

  Wire1.beginTransmission(INA226_I2C_ADDR);
  Wire1.write(0x01);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)INA226_I2C_ADDR, (size_t)2) != 2) return false;
  int16_t rawShunt = (int16_t)(((uint16_t)Wire1.read() << 8) | Wire1.read());

  vBusV  = rawBus * 0.00125f;
  iBusMa = (rawShunt * 0.0025f) / INA226_SHUNT_OHMS;
  return true;
}

// ============================================================================
// 1. PARSER PMS7003T [0x42 / 0x4D] (SERIAL0: RX=21, TX=3, 9600 BPS)
// ============================================================================
void pollPMS7003T() {
  static uint8_t pmsBuf[32];
  static uint8_t pmsIdx = 0;

  while (Serial0.available() > 0) {
    uint8_t b = (uint8_t)Serial0.read();

    if (pmsIdx == 0) {
      if (b == 0x42) pmsBuf[pmsIdx++] = b;
    } else if (pmsIdx == 1) {
      if (b == 0x4D) pmsBuf[pmsIdx++] = b;
      else pmsIdx = (b == 0x42) ? 1 : 0;
    } else {
      pmsBuf[pmsIdx++] = b;

      if (pmsIdx == 4) {
        uint16_t frameLen = ((uint16_t)pmsBuf[2] << 8) | pmsBuf[3];
        if (frameLen != 28) {
          pmsIdx = 0;
          continue;
        }
      }

      if (pmsIdx >= 32) {
        uint16_t sum = 0;
        for (uint8_t i = 0; i < 30; i++) sum += pmsBuf[i];
        uint16_t rxSum = ((uint16_t)pmsBuf[30] << 8) | pmsBuf[31];

        if (sum == rxSum) {
          latestPm25    = ((uint16_t)pmsBuf[12] << 8) | pmsBuf[13];
          latestPm10    = ((uint16_t)pmsBuf[14] << 8) | pmsBuf[15];
          int16_t rawT  = (int16_t)(((uint16_t)pmsBuf[24] << 8) | pmsBuf[25]);
          uint16_t rawH = ((uint16_t)pmsBuf[26] << 8) | pmsBuf[27];
          latestPmsTemp = rawT / 10.0f;
          latestPmsHum  = rawH / 10.0f;
          lastPmsMs     = millis();
        }
        pmsIdx = 0;
      }
    }
  }
}

// ============================================================================
// 2. QUERY CO2 MH-Z19B [0xFF / 0x86] (SERIAL0: RX=21, TX=3, 9600 BPS)
// ============================================================================
bool queryMHZ19B(uint16_t &co2Ppm, int &tempC) {
  while (Serial0.available() > 0) (void)Serial0.read();

  const uint8_t cmd[9] = {0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79};
  Serial0.write(cmd, sizeof(cmd));
  Serial0.flush();

  unsigned long start = millis();
  uint8_t resp[9];
  uint8_t idx = 0;
  while ((millis() - start) < 120UL && idx < 9) {
    if (Serial0.available() > 0) resp[idx++] = (uint8_t)Serial0.read();
  }

  if (idx != 9 || resp[0] != 0xFF || resp[1] != 0x86) return false;

  uint8_t checksum = 0;
  for (uint8_t i = 1; i < 8; i++) checksum += resp[i];
  checksum = (uint8_t)(0xFF - checksum + 1);
  if (checksum != resp[8]) return false;

  uint16_t val = ((uint16_t)resp[2] << 8) | resp[3];
  if (val == 0 || val > 10000) return false;

  co2Ppm = val;
  tempC  = (int)resp[4] - 40;
  return true;
}

// ============================================================================
// PENGIRIMAN FRAME 12-BYTE KE STM32WLE5 (PA3)
// ============================================================================
void sendSensorFrame(uint8_t sensorId, int16_t val1, uint16_t val2, float vBusV, float iBusMa) {
  uint16_t v_bus = (uint16_t)roundf(vBusV * 100.0f);
  int16_t  i_bus = (int16_t)roundf(iBusMa * 10.0f);

  uint8_t payload[PAYLOAD_SIZE];
  uint16_t u_val1 = (uint16_t)val1;
  uint16_t u_ibus = (uint16_t)i_bus;

  payload[0] = sensorId;
  payload[1] = (uint8_t)(u_val1 >> 8);
  payload[2] = (uint8_t)(u_val1 & 0xFF);
  payload[3] = (uint8_t)(val2 >> 8);
  payload[4] = (uint8_t)(val2 & 0xFF);
  payload[5] = (uint8_t)(v_bus >> 8);
  payload[6] = (uint8_t)(v_bus & 0xFF);
  payload[7] = (uint8_t)(u_ibus >> 8);
  payload[8] = (uint8_t)(u_ibus & 0xFF);

  uint8_t frame[12];
  frame[0] = FRAME_HEADER_0;
  frame[1] = FRAME_HEADER_1;
  memcpy(&frame[2], payload, PAYLOAD_SIZE);
  frame[11] = calcFrameCrc8(payload, PAYLOAD_SIZE);

  Serial1.write(frame, sizeof(frame));

  Serial.printf("[TX -> STM32] ID=%u | val1=%d | val2=%u | Vbus=%.2fV | Ibus=%.1fmA | Frame: ",
                sensorId, val1, val2, vBusV, iBusMa);
  for (uint8_t i = 0; i < sizeof(frame); i++) {
    if (frame[i] < 0x10) Serial.print('0');
    Serial.print(frame[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
  pinMode(BUZZER_EN_PIN, OUTPUT);
  digitalWrite(BUZZER_EN_PIN, LOW);
  pinMode(RGB_R_PIN, OUTPUT);
  pinMode(RGB_G_PIN, OUTPUT);
  pinMode(RGB_B_PIN, OUTPUT);
  digitalWrite(RGB_R_PIN, LOW);
  digitalWrite(RGB_G_PIN, LOW);
  digitalWrite(RGB_B_PIN, LOW);

  Serial.begin(115200);
  unsigned long usbWait = millis();
  while (!Serial && (millis() - usbWait < 3500UL)) {
    delay(10);
  }
  delay(300);

  Serial1.begin(UART_LORA_BAUD, SERIAL_8N1, UART_LORA_RX_PIN, UART_LORA_TX_PIN);
  Serial0.begin(UART_SENSOR_BAUD, SERIAL_8N1, UART_SENSOR_RX_PIN, UART_SENSOR_TX_PIN);

  Wire1.begin(INA_I2C_SDA_PIN, INA_I2C_SCL_PIN);
  Wire1.setTimeOut(50);

  ina226Ready = initINA226();

  Serial.println("\n=== Node Sensor IIoT ESP32-C6 (UART: MH-Z19B & PMS7003T) ===");
  Serial.printf("INA226 (0x40)      : %s\n", ina226Ready ? "TERDETEKSI" : "Tidak terpasang");
  Serial.printf("UART Sensor (21/3) : Auto-detect PMS7003T [42 4D] / MH-Z19B [FF 86] @ %d bps\n",
                UART_SENSOR_BAUD);
  Serial.printf("Interval Kirim     : %lu ms\n", READ_INTERVAL_MS);
  Serial.flush();
}

void loop() {
  // Baca stream aktif PMS7003T terus-menerus tanpa blocking
  pollPMS7003T();

  unsigned long now = millis();
  if (now - lastCycleMs < READ_INTERVAL_MS) return;
  lastCycleMs = now;

  if (!ina226Ready) ina226Ready = initINA226();

  float vBusV  = 0.0f;
  float iBusMa = 0.0f;
  if (ina226Ready && !readINA226(vBusV, iBusMa)) {
    restoreInaI2cBus();
  }

  Serial.println("------------------------------------------------------------");
  if (ina226Ready) {
    Serial.printf("[INA226]   Vbus: %.2f V | Ibus: %.1f mA\n", vBusV, iBusMa);
  }

  // Cek apakah PMS7003T sedang aktif mengirim data
  if (lastPmsMs != 0 && (now - lastPmsMs) < PMS_TIMEOUT_MS) {
    Serial.printf("[PMS7003T] PM2.5: %u ug/m3 | PM10: %u ug/m3 | T: %.1f C | RH: %.1f %%\n",
                  latestPm25, latestPm10, latestPmsTemp, latestPmsHum);
    sendSensorFrame(SENSOR_ID_PMS7003T, (int16_t)latestPm25, latestPm10, vBusV, iBusMa);
    return;
  }

  // Jika tidak ada aliran PMS7003T, kirim perintah query ke MH-Z19B
  uint16_t co2Ppm = 0;
  int mhzTempC = 0;
  if (queryMHZ19B(co2Ppm, mhzTempC)) {
    Serial.printf("[MH-Z19B]  CO2: %u ppm | Temp internal: %d C\n", co2Ppm, mhzTempC);
    sendSensorFrame(SENSOR_ID_CO2, (int16_t)co2Ppm, 0, vBusV, iBusMa);
    return;
  }

  Serial.println("[INFO] Belum ada data valid dari PMS7003T maupun MH-Z19B pada Serial0 (RX=21, TX=3).");
}