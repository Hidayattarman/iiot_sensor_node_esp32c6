#include <Wire.h>
#include <math.h>
#include <string.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>
#include <DFRobot_MultiGasSensor.h>

#define SENSOR_I2C_SDA_PIN    23    // Bus I2C Utama -> BME680, CO, CO2
#define SENSOR_I2C_SCL_PIN    22
#define INA_I2C_SDA_PIN       6     // Bus I2C Daya -> INA226 (0x40)
#define INA_I2C_SCL_PIN       7
#define UART_LORA_TX_PIN      11    // STM32WLE5 PA3 (USART2_RX)
#define UART_LORA_RX_PIN      10    // STM32WLE5 PA2 (USART2_TX)
#define UART_LORA_BAUD        115200
#define BUZZER_EN_PIN         18
#define RGB_R_PIN             19
#define RGB_G_PIN             20
#define RGB_B_PIN             0

// ALAMAT I2C & KONFIGURASI PROTOKOL //

#define INA226_I2C_ADDR       0x40
#define INA226_SHUNT_OHMS     0.10f // Resistor shunt R100 (0.1 Ohm)
#define CO_I2C_ADDR           0x74  // Default DFRobot SEN0466 (pastikan tidak bentrok 0x77)
#define FRAME_HEADER_0        0xAA
#define FRAME_HEADER_1        0x55
#define PAYLOAD_SIZE          9

// Interval akuisisi & kirim (5 detik untuk uji; samakan dengan APP_TX_DUTYCYCLE saat produksi)
#define READ_INTERVAL_MS      5000UL

enum SensorId : uint8_t {
  SENSOR_ID_NONE        = 0,
  SENSOR_ID_BME680      = 1,  // val1 = temp*10, val2 = humidity*10
  SENSOR_ID_CO_I2C      = 2,  // val1 = CO ppm*10, val2 = 0
  SENSOR_ID_PMS7003T    = 3,
  SENSOR_ID_CO2         = 4,  // val1 = CO2 ppm, val2 = 0
  SENSOR_ID_H2S_SEN0568 = 5
};

enum Co2DriverType : uint8_t {
  CO2_DRV_NONE = 0,
  CO2_DRV_SCD4X,    // Sensirion SCD40 / SCD41 / DFRobot SEN0536 (0x62)
  CO2_DRV_SCD30,    // Sensirion SCD30 / DFRobot SEN0483 (0x61)
  CO2_DRV_ENS160,   // ScioSense ENS160 / DFRobot SEN0514 (0x53 / 0x52)
  CO2_DRV_CCS811    // ams CCS811 (0x5A / 0x5B)
};

Adafruit_BME680 bme(&Wire);
DFRobot_GAS_I2C coGas(&Wire, CO_I2C_ADDR);

bool ina226Ready = false;
bool bme680Ready = false;
bool coI2cReady  = false;
uint8_t bmeAddr  = 0x77;

Co2DriverType co2Driver = CO2_DRV_NONE;
uint8_t co2Addr = 0x00;

uint8_t rrSlot = 0;
unsigned long lastCycleMs = 0;

// ============================================================================
// UTILITAS I2C & CRC
// ============================================================================
bool i2cDevicePresent(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return (bus.endTransmission() == 0);
}

void scanI2cBus(TwoWire &bus, const char *label) {
  Serial.printf("[I2C Scan] %s: ", label);
  uint8_t count = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    if (i2cDevicePresent(bus, addr)) {
      Serial.printf("0x%02X ", addr);
      count++;
    }
  }
  if (count == 0) {
    Serial.print("Tidak ada perangkat");
  }
  Serial.println();
}

void restoreSensorI2cBus() {
  Wire.end();
  delay(5);
  Wire.begin(SENSOR_I2C_SDA_PIN, SENSOR_I2C_SCL_PIN);
  Wire.setClock(100000);
}

void restoreInaI2cBus() {
  Wire1.end();
  delay(5);
  Wire1.begin(INA_I2C_SDA_PIN, INA_I2C_SCL_PIN);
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

// CRC-8 Sensor Sensirion SCD4x / SCD30 (Polinomial 0x31, Init 0xFF)
uint8_t calcSensirionCrc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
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
// 1. DRIVER BME680 (BUS WIRE: GPIO 23 / 22, ALAMAT 0x77 / 0x76)
// ============================================================================
bool initBME680() {
  if (bme.begin(0x77, &Wire)) {
    bmeAddr = 0x77;
  } else if (bme.begin(0x76, &Wire)) {
    bmeAddr = 0x76;
  } else {
    return false;
  }

  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);
  return true;
}

bool readBME680(float &tempC, float &humPct, float &pressHpa, float &gasKOhm) {
  if (!i2cDevicePresent(Wire, bmeAddr)) {
    bme680Ready = false;
    return false;
  }
  if (!bme.performReading()) return false;
  tempC    = bme.temperature;
  humPct   = bme.humidity;
  pressHpa = bme.pressure / 100.0f;
  gasKOhm  = bme.gas_resistance / 1000.0f;
  return true;
}

// ============================================================================
// 2. DRIVER CO I2C - DFROBOT SEN0466 (BUS WIRE: GPIO 23 / 22, ALAMAT 0x74)
// ============================================================================
bool initCOI2C() {
  if (!i2cDevicePresent(Wire, CO_I2C_ADDR)) return false;
  if (!coGas.begin()) return false;
  coGas.changeAcquireMode(coGas.PASSIVITY);
  coGas.setTempCompensation(coGas.ON);
  return true;
}

bool readCOI2C(float &coPpm) {
  if (!i2cDevicePresent(Wire, CO_I2C_ADDR)) {
    coI2cReady = false;
    return false;
  }
  float val = coGas.readGasConcentrationPPM();
  if (isnan(val) || val < 0.0f) return false;
  coPpm = val;
  return true;
}

// ============================================================================
// 3. DRIVER CO2 I2C MULTI-CHIP (SCD40/41, SCD30, ENS160, CCS811)
// ============================================================================
bool initCO2I2C() {
  // A. Cek SCD40 / SCD41 / DFRobot SEN0536 (Alamat 0x62)
  if (i2cDevicePresent(Wire, 0x62)) {
    // Kirim perintah start_periodic_measurement (0x21B1)
    Wire.beginTransmission(0x62);
    Wire.write(0x21);
    Wire.write(0xB1);
    if (Wire.endTransmission() == 0) {
      co2Driver = CO2_DRV_SCD4X;
      co2Addr = 0x62;
      return true;
    }
  }

  // B. Cek SCD30 / DFRobot SEN0483 (Alamat 0x61)
  if (i2cDevicePresent(Wire, 0x61)) {
    // Kirim perintah trigger_continuous_measurement (0x0010, arg 0x0000, CRC 0x81)
    Wire.beginTransmission(0x61);
    Wire.write(0x00);
    Wire.write(0x10);
    Wire.write(0x00);
    Wire.write(0x00);
    Wire.write(0x81);
    if (Wire.endTransmission() == 0) {
      co2Driver = CO2_DRV_SCD30;
      co2Addr = 0x61;
      return true;
    }
  }

  // C. Cek ENS160 / DFRobot SEN0514 (Alamat 0x53 atau 0x52)
  const uint8_t ensAddrs[2] = {0x53, 0x52};
  for (uint8_t i = 0; i < 2; i++) {
    uint8_t addr = ensAddrs[i];
    if (i2cDevicePresent(Wire, addr)) {
      Wire.beginTransmission(addr);
      Wire.write(0x00); // Register PART_ID
      if (Wire.endTransmission(false) == 0 && Wire.requestFrom(addr, (size_t)2) == 2) {
        uint16_t partId = (uint16_t)Wire.read() | ((uint16_t)Wire.read() << 8);
        if (partId == 0x0160) {
          Wire.beginTransmission(addr);
          Wire.write(0x10); // Register OPMODE
          Wire.write(0x02); // Standard Gas Sensing Mode
          Wire.endTransmission();
          co2Driver = CO2_DRV_ENS160;
          co2Addr = addr;
          return true;
        }
      }
    }
  }

  // D. Cek CCS811 (Alamat 0x5A atau 0x5B)
  const uint8_t ccsAddrs[2] = {0x5A, 0x5B};
  for (uint8_t i = 0; i < 2; i++) {
    uint8_t addr = ccsAddrs[i];
    if (i2cDevicePresent(Wire, addr)) {
      Wire.beginTransmission(addr);
      Wire.write(0x20); // Register HW_ID
      if (Wire.endTransmission(false) == 0 && Wire.requestFrom(addr, (size_t)1) == 1) {
        if (Wire.read() == 0x81) {
          Wire.beginTransmission(addr);
          Wire.write(0xF4); // APP_START
          Wire.endTransmission();
          delay(10);
          Wire.beginTransmission(addr);
          Wire.write(0x01); // MEAS_MODE
          Wire.write(0x10); // Mode 1 (pengukuran tiap 1 detik)
          Wire.endTransmission();
          co2Driver = CO2_DRV_CCS811;
          co2Addr = addr;
          return true;
        }
      }
    }
  }

  co2Driver = CO2_DRV_NONE;
  co2Addr = 0x00;
  return false;
}

bool readCO2I2C(uint16_t &co2Ppm) {
  if (co2Driver == CO2_DRV_NONE) return false;
  if (!i2cDevicePresent(Wire, co2Addr)) {
    co2Driver = CO2_DRV_NONE;
    return false;
  }

  if (co2Driver == CO2_DRV_SCD4X) {
    // Cek get_data_ready_status (0xE4B8)
    Wire.beginTransmission(co2Addr);
    Wire.write(0xE4);
    Wire.write(0xB8);
    if (Wire.endTransmission() != 0) return false;
    delay(2);
    if (Wire.requestFrom(co2Addr, (size_t)3) != 3) return false;
    uint8_t st[3] = { (uint8_t)Wire.read(), (uint8_t)Wire.read(), (uint8_t)Wire.read() };
    if (calcSensirionCrc8(st, 2) != st[2]) return false;
    uint16_t readyBits = (((uint16_t)st[0] << 8) | st[1]) & 0x07FF;
    if (readyBits == 0) return false; // Data belum siap (< 5 detik)

    // Baca pengukuran read_measurement (0xEC05)
    Wire.beginTransmission(co2Addr);
    Wire.write(0xEC);
    Wire.write(0x05);
    if (Wire.endTransmission() != 0) return false;
    delay(2);
    if (Wire.requestFrom(co2Addr, (size_t)9) != 9) return false;
    uint8_t buf[9];
    for (uint8_t i = 0; i < 9; i++) buf[i] = (uint8_t)Wire.read();
    if (calcSensirionCrc8(&buf[0], 2) != buf[2]) return false;

    uint16_t val = ((uint16_t)buf[0] << 8) | buf[1];
    if (val == 0 || val > 40000) return false;
    co2Ppm = val;
    return true;
  }

  if (co2Driver == CO2_DRV_SCD30) {
    // Cek get_data_ready (0x0202)
    Wire.beginTransmission(co2Addr);
    Wire.write(0x02);
    Wire.write(0x02);
    if (Wire.endTransmission() != 0) return false;
    delay(3);
    if (Wire.requestFrom(co2Addr, (size_t)3) != 3) return false;
    uint8_t st[3] = { (uint8_t)Wire.read(), (uint8_t)Wire.read(), (uint8_t)Wire.read() };
    if (calcSensirionCrc8(st, 2) != st[2]) return false;
    if ((((uint16_t)st[0] << 8) | st[1]) != 1) return false;

    // Baca read_measurement (0x0300)
    Wire.beginTransmission(co2Addr);
    Wire.write(0x03);
    Wire.write(0x00);
    if (Wire.endTransmission() != 0) return false;
    delay(3);
    if (Wire.requestFrom(co2Addr, (size_t)18) != 18) return false;
    uint8_t buf[18];
    for (uint8_t i = 0; i < 18; i++) buf[i] = (uint8_t)Wire.read();
    if (calcSensirionCrc8(&buf[0], 2) != buf[2]) return false;
    if (calcSensirionCrc8(&buf[3], 2) != buf[5]) return false;

    uint32_t raw = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
                   ((uint32_t)buf[3] << 8)  | (uint32_t)buf[4];
    float co2Float = 0.0f;
    memcpy(&co2Float, &raw, sizeof(co2Float));
    if (isnan(co2Float) || co2Float <= 0.0f || co2Float > 40000.0f) return false;
    co2Ppm = (uint16_t)roundf(co2Float);
    return true;
  }

  if (co2Driver == CO2_DRV_ENS160) {
    Wire.beginTransmission(co2Addr);
    Wire.write(0x24); // Register DATA_ECO2
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(co2Addr, (size_t)2) != 2) return false;
    uint16_t val = (uint16_t)Wire.read() | ((uint16_t)Wire.read() << 8);
    if (val < 400) return false; // Masih tahap warm-up awal
    co2Ppm = val;
    return true;
  }

  if (co2Driver == CO2_DRV_CCS811) {
    Wire.beginTransmission(co2Addr);
    Wire.write(0x02); // Register ALG_RESULT_DATA
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(co2Addr, (size_t)2) != 2) return false;
    uint16_t val = ((uint16_t)Wire.read() << 8) | Wire.read();
    if (val < 400) return false;
    co2Ppm = val;
    return true;
  }

  return false;
}

const char* getCo2DriverName() {
  switch (co2Driver) {
    case CO2_DRV_SCD4X:  return "SCD40/SCD41";
    case CO2_DRV_SCD30:  return "SCD30";
    case CO2_DRV_ENS160: return "ENS160 (eCO2)";
    case CO2_DRV_CCS811: return "CCS811 (eCO2)";
    default:             return "Tidak terpasang";
  }
}

// ============================================================================
// PENGIRIMAN FRAME 12-BYTE KE STM32WLE5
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
  delay(1500);

  Serial1.begin(UART_LORA_BAUD, SERIAL_8N1, UART_LORA_RX_PIN, UART_LORA_TX_PIN);

  Wire.begin(SENSOR_I2C_SDA_PIN, SENSOR_I2C_SCL_PIN);
  Wire.setClock(100000);
  Wire1.begin(INA_I2C_SDA_PIN, INA_I2C_SCL_PIN);

  Serial.println("\n=== Node Sensor IIoT ESP32-C6 (All-I2C: BME680, CO, CO2, INA226) ===");
  scanI2cBus(Wire,  "Wire Sensor (SDA=23, SCL=22)");
  scanI2cBus(Wire1, "Wire1 INA226 (SDA=6, SCL=7)");

  ina226Ready = initINA226();
  Serial.printf("INA226 (0x40)  : %s\n", ina226Ready ? "TERDETEKSI" : "Tidak terpasang");

  bme680Ready = initBME680();
  if (bme680Ready) {
    Serial.printf("BME680 (0x%02X)  : TERDETEKSI\n", bmeAddr);
  } else {
    Serial.println("BME680         : Tidak terpasang");
  }

  coI2cReady = initCOI2C();
  Serial.printf("CO I2C (0x%02X)  : %s\n", CO_I2C_ADDR, coI2cReady ? "TERDETEKSI" : "Tidak terpasang");

  if (initCO2I2C()) {
    Serial.printf("CO2 I2C (0x%02X) : TERDETEKSI (%s)\n", co2Addr, getCo2DriverName());
  } else {
    Serial.println("CO2 I2C        : Tidak terpasang");
  }
}

void loop() {
  unsigned long now = millis();
  if (now - lastCycleMs < READ_INTERVAL_MS) return;
  lastCycleMs = now;

  // Auto-reconnect jika sensor dipasang belakangan (hot-plug)
  if (!ina226Ready) ina226Ready = initINA226();
  if (!bme680Ready) bme680Ready = initBME680();
  if (!coI2cReady)  coI2cReady  = initCOI2C();
  if (co2Driver == CO2_DRV_NONE) (void)initCO2I2C();

  float vBusV  = 0.0f;
  float iBusMa = 0.0f;
  if (ina226Ready && !readINA226(vBusV, iBusMa)) {
    restoreInaI2cBus();
  }

  bool hasData[6]  = {false, false, false, false, false, false};
  int16_t  sVal1[6] = {0};
  uint16_t sVal2[6] = {0};

  Serial.println("------------------------------------------------------------");
  if (ina226Ready) {
    Serial.printf("[INA226]  Vbus: %.2f V | Ibus: %.1f mA\n", vBusV, iBusMa);
  }

  // 1. Baca BME680 -> ID 1
  float tempC = 0, humPct = 0, pressHpa = 0, gasKOhm = 0;
  if (bme680Ready && readBME680(tempC, humPct, pressHpa, gasKOhm)) {
    hasData[SENSOR_ID_BME680] = true;
    sVal1[SENSOR_ID_BME680]   = (int16_t)roundf(tempC * 10.0f);
    sVal2[SENSOR_ID_BME680]   = (uint16_t)roundf(humPct * 10.0f);
    Serial.printf("[BME680]  Suhu: %.2f C | RH: %.2f %% | Tekanan: %.2f hPa | Gas: %.2f kOhm\n",
                  tempC, humPct, pressHpa, gasKOhm);
  } else if (bme680Ready) {
    restoreSensorI2cBus();
  }

  // 2. Baca CO I2C (DFRobot SEN0466) -> ID 2
  float coPpm = 0;
  if (coI2cReady && readCOI2C(coPpm)) {
    hasData[SENSOR_ID_CO_I2C] = true;
    sVal1[SENSOR_ID_CO_I2C]   = (int16_t)roundf(coPpm * 10.0f);
    sVal2[SENSOR_ID_CO_I2C]   = 0;
    Serial.printf("[CO I2C]  Konsentrasi CO: %.2f ppm\n", coPpm);
  }

  // 3. Baca CO2 I2C -> ID 4
  uint16_t co2Ppm = 0;
  if (co2Driver != CO2_DRV_NONE && readCO2I2C(co2Ppm)) {
    hasData[SENSOR_ID_CO2] = true;
    sVal1[SENSOR_ID_CO2]   = (int16_t)co2Ppm;
    sVal2[SENSOR_ID_CO2]   = 0;
    Serial.printf("[CO2 I2C] Konsentrasi CO2: %u ppm (%s)\n", co2Ppm, getCo2DriverName());
  }

  // Kirim satu sensor aktif secara round-robin ke STM32WLE5
  bool sent = false;
  for (uint8_t step = 0; step < 5; step++) {
    uint8_t id = (uint8_t)(((rrSlot + step) % 5) + 1);
    if (hasData[id]) {
      sendSensorFrame(id, sVal1[id], sVal2[id], vBusV, iBusMa);
      rrSlot = (uint8_t)(id % 5);
      sent = true;
      break;
    }
  }

  if (!sent) {
    Serial.println("[INFO] Belum ada data valid dari BME680, CO, maupun CO2 pada bus I2C.");
  }
}