# ESP32 UAV Telemetry System (ESP-NOW Long Range + BMP280 + DHT11 + MPU6050 + GY-271)

A zero-config wireless UAV telemetry system using **two ESP32 boards** communicating directly over **ESP-NOW Long Range (2.4 GHz, +20 dBm)** and a standalone **Windows Ground Station `.exe`**:

1. **Airborne UAV Transmitter (`firmware/uav_transmitter/`)** — ESP32 reading **BMP280** (barometer/altimeter), **DHT11** (temp/humidity), **MPU6050** (6-axis IMU), and **GY-271** (3-axis magnetometer/compass, auto-detecting `QMC5883L` and `HMC5883L`), transmitting atomic 110-byte CRC-16 packets over **ESP-NOW Long Range**.
2. **Ground Station Receiver (`firmware/ground_receiver/`)** — Second ESP32 plugged directly into the Windows PC via USB (zero external radio wiring or libraries needed!). Captures real per-packet **RSSI (dBm)** and **LQI (%)**, streams JSON telemetry over USB Serial (`115200 baud`) to `UAV_GroundStation.exe`, and sends bidirectional remote commands back to the UAV (`TARE`, `CALIB`, `MAGCAL`, `RATE`, `QNH`, `PA`).
3. **Windows PC Ground Control Station (`UAV_GroundStation.exe`)** — Standalone native Windows `.exe` with USB COM port selector, dark cockpit UI, Artificial Horizon + live GY-271 magnetic heading compass tape, 4 real-time charts, sensor health pills, built-in flight simulator, and real-time **CSV (35 columns) & TXT flight logging**.

---

## System Architecture

```text
[ UAV AIRBORNE NODE ]                        ESP-NOW Long Range (Ch 6, 20 dBm)        [ GROUND RECEIVER NODE ]          USB Serial (115200)          [ WINDOWS PC ]
ESP32 DevKit v1                             ===================================>     ESP32 DevKit v1 (USB Only!)        ===================>         UAV_GroundStation.exe
 ├─ BMP280   (I2C 0x76/0x77)                Atomic 110B CRC-16 Telemetry Packet      (Built-in 2.4 GHz Radio)           JSON Telemetry + RSSI        ├─ Live HUD & Compass
 ├─ MPU6050  (I2C 0x68/0x69)                <===================================                                        <===================         ├─ 4 Live Plots
 ├─ GY-271   (I2C 0x0D/0x1E)                  14B CRC-16 Remote Command Burst                                           TARE/CALIB/MAGCAL/PA         ├─ CSV (.csv) Logger
 └─ DHT11    (GPIO 4)                                                                                                                                └─ TXT (.txt) Logger
```

---

## 1. Hardware Wiring Schematic

### Node 1 — Airborne UAV Transmitter (ESP32 DevKit v1)

**BMP280**, **MPU6050**, and **GY-271** share the I2C bus (`GPIO 21` / `GPIO 22`) on distinct addresses (`0x76/0x77`, `0x68/0x69`, `0x0D/0x1E`).

| Module | Module Pin | ESP32 Pin | Bus / Signal | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **BMP280** *(Barometer)* | `VCC` / `GND` | `3.3V` / `GND` | Power (3.3V) | 3.3V only |
| | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | Shared I2C | Auto-detects `0x76` or `0x77` |
| **MPU6050** *(6-Axis IMU)* | `VCC` / `GND` | `3.3V` / `GND` | Power (3.3V) | Keeps I2C levels safe at 3.3V |
| | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | Shared I2C | Auto-detects `0x68` or `0x69` |
| **GY-271** *(Magnetometer)* | `VCC` / `GND` | `3.3V` / `GND` | Power (3.3V) | Mount away from motors, ESCs, and battery leads |
| | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | Shared I2C | Auto-detects `QMC5883L (0x0D)` or `HMC5883L (0x1E)` |
| **DHT11** *(Temp/Humidity)* | `VCC` / `GND` | `3.3V` / `GND` | Power (3.3V) | Common ground |
| | `DATA` (`S`) | `GPIO 4` | 1-Wire Digital | Add **10 kΩ pull-up** to `3.3V` if bare 4-pin sensor |
| **Status LED** | Onboard LED | `GPIO 2` | Digital Out | Slow blink = all 4 sensors OK; fast blink = sensor fault |

### Node 2 — Ground Station Receiver (ESP32 DevKit v1)

- **No external radio wiring required!** Just plug the Ground Station ESP32 into your Windows PC with a USB data cable. (If an NRF24 module is still physically wired to SPI pins, it can be left untouched — ESP-NOW does not use SPI.)
- Onboard LED (`GPIO 2`) flashes on every received ESP-NOW packet from the UAV.

---

## 2. Flashing Both ESP32 Boards

### Arduino IDE
1. Install the **esp32** board package via *Boards Manager* (works on both Arduino ESP32 Core **2.x** and **3.x**).
2. Install only **2 libraries** via *Library Manager* (needed for UAV Transmitter only; Ground Receiver requires **zero** external libraries!):
   - **Adafruit BMP280 Library** (by Adafruit)
   - **DHT sensor library** (by Adafruit)
3. Flash **`firmware/uav_transmitter/uav_transmitter.ino`** to the airborne UAV ESP32.
4. Flash **`firmware/ground_receiver/ground_receiver.ino`** to the Ground Station ESP32.
5. **No MAC address copying needed!** Both boards automatically pair via zero-config ESP-NOW Long Range on Channel 6.

### PlatformIO (VS Code)
```bash
pio run -e uav_transmitter -t upload
pio run -e ground_receiver -t upload
```

---

## 3. Using `UAV_GroundStation.exe`

1. Plug your **Ground Station ESP32** into the PC via USB.
2. Double-click **`UAV_GroundStation.exe`**.
3. Select the Ground Station ESP32's **COM port** (click **`↻`** to refresh, keep `115200` baud) and click **`Connect USB`**.
   - *(Or click **`Demo Flight`** to test the HUD, compass tape, charts, and CSV/TXT logging immediately.)*
4. **Recording CSV & TXT Files:**
   - Pick **`CSV + TXT (Both)`**, **`CSV Only (.csv)`**, or **`TXT Only (.txt)`** and click **`● Record`** (or enable **`Auto`**). Every packet is flushed immediately to `telemetry_logs/`.
   - Click **`Export...`** anytime to save buffered telemetry to `.csv` or `.txt`.
5. **Remote UAV Commands (Ground PC → Ground ESP32 → ESP-NOW → UAV ESP32):**
   - **`Tare Alt`**: Zeros BMP280 relative altitude (`0.00 m AGL`).
   - **`Calib IMU`**: Re-zeros MPU6050 gyro/level offsets (keep UAV flat & still).
   - **`Calib Mag`**: Starts 10-second figure-8 hard-iron/soft-iron GY-271 calibration.
   - **`Set Pwr`** (`MAX` 20 dBm / `HIGH` 17 dBm / `LOW` 14 dBm / `MIN` 8 dBm): Adjusts ESP-NOW radio TX power on both ESP32s.
   - **`Set Hz`**: Changes live telemetry rate (`2 / 5 / 10 / 20 Hz`).

### CSV Telemetry Columns (35 Fields)
`LocalTime`, `Seq`, `EspUptime_ms`, `BMP_Temp_C`, `Pressure_hPa`, `Alt_ASL_m`, `Alt_AGL_m`, `VSpeed_ms`, `DHT_Temp_C`, `Humidity_pct`, `DewPoint_C`, `Ax_g`, `Ay_g`, `Az_g`, `Gx_dps`, `Gy_dps`, `Gz_dps`, `Roll_deg`, `Pitch_deg`, `Yaw_deg`, `Total_G`, `IMU_Temp_C`, `MagX_uT`, `MagY_uT`, `MagZ_uT`, `MagField_uT`, `Heading_deg`, `RF_LQI_pct`, `RF_RSSI_dBm`, `RF_TX_PWR`, `BMP_OK`, `DHT_OK`, `MPU_OK`, `MAG_OK`, `Rate_Hz`

---

## 4. Rebuilding `UAV_GroundStation.exe`

```bat
ground_station\build.bat
```
