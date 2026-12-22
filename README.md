$readme = @'
# IIoT Sensor Node — Firmware ESP32-C6 (Multi-Protokol)

Firmware node akuisisi data berbasis **ESP32-C6-WROOM-1** untuk membaca sensor lingkungan dan gas melalui tiga protokol komunikasi (**I2C**, **UART**, dan **Analog/ADC**), memantau daya input melalui **INA226**, lalu meneruskan data dalam format **frame biner 12-byte** ke modem LoRaWAN **STM32WLE5**.

---

## Ringkasan Varian Firmware

| Varian | Path Sketch | Sensor yang Didukung | Antarmuka / Pin | `sensor_id` | Library Eksternal |
| :--- | :--- | :--- | :--- | :---: | :--- |
| **I2C** | `firmware/esp32_c6/esp32c6_newcode_i2c/` | BME680/BME688, CO (DFRobot SEN0466), CO2 I2C (SCD40/41, SCD30, ENS160, CCS811) | `Wire` (`GPIO 23` SDA, `GPIO 22` SCL, 100 kHz) | `1`, `2`, `4` | `Adafruit Unified Sensor`, `Adafruit BME680`, `DFRobot_MultiGasSensor` |
| **UART** | `firmware/esp32_c6/esp32c6_newcode_uart/` | PMS7003T, CO2 MH-Z19B (auto-detect, tidak dipasang paralel) | `Serial0` (`GPIO 21` RX, `GPIO 3` TX, 9600 bps) | `3`, `4` | Tidak ada (bawaan core) |
| **Analog** | `firmware/esp32_c6/esp32c6_newcode_analog/` | H2S (SEN0568), CH4 (MEMS), LPG (MQ-5) — satu modul aktif per node | `ADC1_CH2` (Pin fisik 27 / `GPIO 2`, maks. 3.3 V) | `5`, `6`, `7` | Tidak ada (`Preferences.h` bawaan core) |

---

## Pemetaan Pinout ESP32-C6-WROOM-1

| Fungsi | GPIO | Keterangan |
| :--- | :---: | :--- |
| **INA226 SDA / SCL** | `6` / `7` | Alamat `0x40`, resistor shunt `0.10 Ω` (`R100`). Varian I2C memakai `Wire1`; varian UART & Analog memakai `Wire`. |
| **I2C Sensor SDA / SCL** | `23` / `22` | Khusus varian I2C (`BME680/BME688`, `SEN0466`, `CO2 I2C`). |
| **UART Sensor RX / TX** | `21` / `3` | Khusus varian UART (`Serial0`, `9600` bps). |
| **Analog Gas ADC** | `2` | **Pin fisik 27** pada modul (`ADC1_CH2`, 12-bit, `ADC_11db`). |
| **UART ke STM32WLE5** | `11` (TX) / `10` (RX) | `Serial1` `115200` bps ke `PA3` (`USART2_RX`) / `PA2` (`USART2_TX`) STM32WLE5. |
| **Buzzer Enable** | `18` | Diinisialisasi `LOW` saat boot. |
| **LED RGB (R / G / B)** | `19` / `20` / `0` | Diinisialisasi `LOW` saat boot. |

**Pin yang wajib dihindari:**
- **`GPIO 24`–`30`:** Terhubung ke bus Flash SPI internal ESP32-C6 (penggunaan menyebabkan *boot loop* `TG1_WDT_HPSYS`).
- **`GPIO 12`–`13`:** Antarmuka USB Serial/JTAG internal.
- Jangan tertukar antara **nomor pin fisik modul** (contoh: pin fisik `27`) dan **nomor GPIO** di kode (`GPIO 2`).

---

## Protokol Frame UART 12-Byte (ESP32-C6 → STM32WLE5)

Setiap pengiriman menggunakan `Serial1` (`115200` bps, `8N1`) dengan format **big-endian**:

| Indeks Frame | Field | Ukuran | Deskripsi |
| :---: | :--- | :---: | :--- |
| `0..1` | Header | 2 byte | `0xAA 0x55` |
| `2` | `sensor_id` | 1 byte | ID sensor (`1`–`7`) |
| `3..4` | `val1` | `int16` BE | Nilai utama sensor (skala per ID di bawah) |
| `5..6` | `val2` | `uint16` BE | Nilai sekunder sensor (skala per ID di bawah) |
| `7..8` | `v_bus` | `uint16` BE | Tegangan bus INA226 (`V × 100`) |
| `9..10` | `i_bus` | `int16` BE | Arus bus INA226 (`mA × 10`) |
| `11` | `CRC-8` | 1 byte | Polinomial `0x07`, init `0x00`, dihitung atas 9 byte payload (indeks `2..10`) |

### Pemetaan Payload (`sensor_id`)

| `sensor_id` | Sensor | `val1` | `val2` |
| :---: | :--- | :--- | :--- |
| `1` | `BME680` / `BME688` | Suhu (`°C × 10`) | Kelembapan (`%RH × 10`) |
| `2` | `CO_I2C` (SEN0466) | Konsentrasi CO (`ppm × 10`) | `0` |
| `3` | `PMS7003T` | `PM2.5` (`µg/m³`) | `PM10` (`µg/m³`) |
| `4` | `CO2` (I2C / MH-Z19B) | Konsentrasi CO2 (`ppm`) | `0` |
| `5` | `H2S` (SEN0568, Analog) | Konsentrasi H2S (`ppm × 100`, maks. `50 ppm`) | `Vout` (`V × 100`) |
| `6` | `CH4` (MEMS, Analog) | Konsentrasi CH4 (`ppm` bulat, maks. `10000 ppm`) | `Vout` (`V × 100`) |
| `7` | `LPG` (MQ-5, Analog) | Konsentrasi LPG (`ppm` bulat, maks. `10000 ppm`) | `Vout` (`V × 100`) |

---

## Pengaturan Arduino IDE & Build

1. Buka folder varian sketch yang diinginkan (mis. `firmware/esp32_c6/esp32c6_newcode_analog/esp32c6_newcode_analog.ino`).
2. Di menu **Tools**, pastikan konfigurasi berikut:
   - **Board:** `ESP32C6 Dev Module`
   - **USB CDC On Boot:** `Enabled` *(wajib agar log `Serial` tampil di port USB Type-C)*
   - **Flash Mode:** `DIO`
3. Atur Serial Monitor ke **`115200 baud`** dengan akhiran baris **New Line**.
4. Sesuaikan **`READ_INTERVAL_MS`**:
   - **`30000UL`** (30 detik) untuk operasi produksi agar sinkron dengan `APP_TX_DUTYCYCLE` dan ring buffer FIFO 8-slot STM32WLE5.
   - **`5000UL`** (5 detik) sementara saat pengujian cepat di Serial Monitor.

*(Jika upload gagal dengan `No serial data received`, tahan tombol `BOOT`, tekan `RESET` sekali, mulai upload, lalu lepaskan `BOOT` saat proses penulisan dimulai.)*

---

## Catatan Penting per Protokol

- **Varian I2C:** Atur DIP switch **SEN0466** ke `0x74` (`A1=0, A0=0`) atau `0x75` (`A1=0, A0=1`) agar tidak bertabrakan dengan **BME680/BME688** (`0x76` / `0x77`).
- **Varian UART:** Jangan menghubungkan `PMS7003T` dan `MH-Z19B` secara paralel pada pin `GPIO 21`; firmware otomatis menahan query `MH-Z19B` bila stream `PMS7003T` (`0x42 0x4D`) terdeteksi.
- **Varian Analog (Zero Calibration & PPM):**
  - Pilih modul aktif lewat `#define ACTIVE_ANALOG_SENSOR` (`ANALOG_MODE_H2S`, `ANALOG_MODE_CH4`, atau `ANALOG_MODE_LPG`).
  - Wajib gunakan pembagi tegangan jika output `AO` sensor bekerja di `5 V` (mis. `MQ-5`) agar tegangan masuk ke `GPIO 2` tidak melebihi `3.3 V`, dan sesuaikan `V_DIVIDER_RATIO = (R1 + R2) / R2`.
  - Nilai baseline `V0` dan `R0` (rata-rata 100 sampel udara bersih) disimpan otomatis ke NVS (`Preferences.h`). Perintah Serial Monitor:
    - `CAL` — jalankan Zero Calibration ulang setelah sensor stabil di udara bersih.
    - `SHOW` — tampilkan status, `V0`, `R0`, `V_DIVIDER_RATIO`, dan `Vc`.
    - `CLEAR` — hapus data kalibrasi NVS untuk sensor aktif.
  - Ganti konstanta kurva (`CURVE_A`, `CURVE_B`, `CLEAN_AIR_RATIO`, `LOG_M`, `LOG_B`, atau `LIN_SLOPE`/`LIN_OFFSET`) sesuai datasheet atau hasil regresi chamber sebelum pengambilan data final.
'@
[System.IO.File]::WriteAllText((Join-Path $PWD.Path "README.md"), $readme, (New-Object System.Text.UTF8Encoding($false)))
