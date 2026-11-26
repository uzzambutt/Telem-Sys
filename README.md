# ESP32 UAV Telemetry System (NRF24L01+ PA+LNA + BMP280 + DHT11 + MPU6050 + GY-271)

A long-range wireless UAV telemetry system using **two ESP32 nodes** linked over **2.4 GHz NRF24L01+ PA+LNA** radio modules and a standalone **Windows Ground Station `.exe`**:

1. **Airborne UAV Transmitter (`firmware/uav_transmitter/`)** — ESP32 reading **BMP280** (barometer/altimeter), **DHT11** (temp/humidity), **MPU6050** (6-axis IMU), and **GY-271** (3-axis magnetometer/compass, auto-detecting both `QMC5883L` and `HMC5883L`), transmitting paired 32-byte CRC-16 binary packets over **NRF24L01+ PA+LNA** at 250 kbps (Channel 108 / 2508 MHz, above Wi-Fi congestion).
2. **Ground Station Receiver (`firmware/ground_receiver/`)** — Second ESP32 + **NRF24L01+ PA+LNA** plugged into the PC via USB. Receives RF packets, computes RF Link Quality (`LQI%`) and `RPD` signal level, streams JSON telemetry to the PC over USB Serial (`115200 baud`), and sends bidirectional remote commands back to the UAV inside **NRF24 hardware ACK Payloads** (`TARE`, `CALIB`, `MAGCAL`, `RATE`, `QNH`, `PA`).
3. **Windows PC Ground Control Station (`UAV_GroundStation.exe`)** — Standalone native Windows `.exe` with USB COM auto-detection, dark cockpit UI, Artificial Horizon with live GY-271 magnetic heading compass tape, 4 real-time charts, sensor health pills, built-in flight simulator, and real-time **CSV (35 columns) & TXT flight logging**.

---

## System Architecture

```text
[ UAV AIRBORNE NODE ]                        2.4 GHz RF (Ch 108, 250 kbps)            [ GROUND RECEIVER NODE ]          USB Serial (115200)          [ WINDOWS PC ]
ESP32 DevKit v1                             =============================>           ESP32 DevKit v1                  ===================>         UAV_GroundStation.exe
 ├─ BMP280   (I2C 0x76/0x77)                32B Binary Frame A + Frame B             └─ NRF24L01+ PA+LNA (VSPI)       JSON Telemetry Stream        ├─ Live HUD & Compass
 ├─ MPU6050  (I2C 0x68/0x69)                <=============================                                            <===================         ├─ 4 Live Plots
 ├─ GY-271   (I2C 0x0D/0x1E)                 8B Hardware ACK Cmd Payload                                              TARE/CALIB/MAGCAL/PA         ├─ CSV (.csv) Logger
 ├─ DHT11    (GPIO 4)                                                                                                                              └─ TXT (.txt) Logger
 └─ NRF24L01+ PA+LNA (VSPI)
```

---

## Project Structure

```text
CubeSat/
├── UAV_GroundStation.exe                  # Standalone Windows Ground Station app (double-click to run)
├── README.md                              # Wiring schematics, setup, protocol, and troubleshooting
├── firmware/
│   ├── uav_transmitter/                   # Flash to AIRBORNE UAV ESP32
│   │   ├── uav_transmitter.ino
│   │   ├── config.h
│   │   ├── rf_protocol.h
│   │   ├── mpu6050_driver.h               # Built-in MPU6050 driver (no external IMU library needed)
│   │   └── gy271_driver.h                 # Built-in GY-271 driver (auto-detects QMC5883L & HMC5883L)
│   ├── ground_receiver/                   # Flash to GROUND STATION ESP32 (USB bridge to PC)
│   │   ├── ground_receiver.ino
│   │   ├── config.h
│   │   └── rf_protocol.h
│   └── platformio/
│       └── platformio.ini                 # Optional PlatformIO config (uav_transmitter + ground_receiver)
└── ground_station/
    ├── build.bat                          # One-click rebuild using built-in Windows csc.exe
    └── src/                               # Full C# WinForms Ground Station source code
```

---

## 1. Hardware Schematic Tables

### Node 1 — Airborne UAV Transmitter (ESP32 DevKit v1)

**BMP280**, **MPU6050**, and **GY-271** share the I2C bus (`GPIO 21` / `GPIO 22`) on distinct addresses (`0x76/0x77`, `0x68/0x69`, `0x0D/0x1E`). **NRF24L01+ PA+LNA** uses the hardware VSPI bus (`GPIO 18, 19, 23, 5, 17`).

| Module | Module Pin | ESP32 Pin | Bus / Signal | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **NRF24L01+ PA+LNA** *(Radio)* | `VCC` | `3.3V` *(regulated)* | Power (3.3V) | **CRITICAL: Never use 5V!** Add a **10 µF–100 µF electrolytic + 0.1 µF ceramic capacitor** directly across `VCC` & `GND` (or use a dedicated 3.3V regulator/NRF24 adapter board) to handle 150 mA PA TX bursts |
| | `GND` | `GND` | Ground | Common ground |
| | `CE` | `GPIO 17` | Chip Enable | Defined in `config.h` (`NRF_CE_PIN`) |
| | `CSN` | `GPIO 5` | VSPI CS (`SS`) | Defined in `config.h` (`NRF_CSN_PIN`) |
| | `SCK` | `GPIO 18` | VSPI Clock | Hardware VSPI |
| | `MOSI` | `GPIO 23` | VSPI MOSI | Hardware VSPI |
| | `MISO` | `GPIO 19` | VSPI MISO | Hardware VSPI |
| | `IRQ` | *Not Connected* | Unused | Leave floating |
| **BMP280** *(Barometer)* | `VCC` | `3.3V` | Power (3.3V) | 3.3V only |
| | `GND` | `GND` | Ground | Common ground |
| | `SDA` | `GPIO 21` | Shared I2C Data | Auto-detects `0x76` or `0x77` |
| | `SCL` | `GPIO 22` | Shared I2C Clock | 400 kHz I2C |
| | `CSB` *(if present)* | `3.3V` | I2C Select | Most breakouts tie high internally |
| **MPU6050** *(6-Axis IMU)* | `VCC` | `3.3V` | Power (3.3V) | Keeps I2C bus at 3.3V |
| | `GND` | `GND` | Ground | Common ground |
| | `SDA` | `GPIO 21` | Shared I2C Data | Auto-detects `0x68` or `0x69` |
| | `SCL` | `GPIO 22` | Shared I2C Clock | Shared with BMP280 & GY-271 |
| | `AD0` | `GND` *(or NC)* | I2C Address | `GND`=`0x68`, `3.3V`=`0x69` |
| **GY-271** *(Magnetometer)* | `VCC` | `3.3V` | Power (3.3V) | Mount away from high-current motor/ESC/battery wires |
| | `GND` | `GND` | Ground | Common ground |
| | `SDA` | `GPIO 21` | Shared I2C Data | Auto-detects `QMC5883L (0x0D)` or `HMC5883L (0x1E)` |
| | `SCL` | `GPIO 22` | Shared I2C Clock | Shared with BMP280 & MPU6050 |
| | `DRDY` | *Not Connected* | Unused | Leave floating |
| **DHT11** *(Temp/Humidity)* | `VCC` / `+` | `3.3V` | Power (3.3V) | Works cleanly on 3.3V |
| | `DATA` / `S` | `GPIO 4` | 1-Wire Digital | Add **10 kΩ pull-up resistor** from `GPIO 4` to `3.3V` if using a bare 4-pin sensor |
| | `GND` / `-` | `GND` | Ground | Common ground |
| **Status LED** | Onboard LED | `GPIO 2` | Digital Out | Slow blink = all 4 sensors + NRF24 OK; fast blink = sensor/RF fault |

---

### Node 2 — Ground Station Receiver (ESP32 DevKit v1 USB Bridge)

Plug this ESP32 directly into your Windows PC via USB data cable and connect its **NRF24L01+ PA+LNA** using the exact same VSPI wiring:

| Module | Module Pin | Ground ESP32 Pin | Bus / Signal | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **NRF24L01+ PA+LNA** *(Radio)* | `VCC` | `3.3V` *(regulated)* | Power (3.3V) | **3.3V ONLY + 10 µF–100 µF & 0.1 µF caps** across `VCC`/`GND` (or NRF24 5V→3.3V adapter powered from ESP32 `VIN/5V`) |
| | `GND` | `GND` | Ground | Common ground |
| | `CE` | `GPIO 17` | Chip Enable | Matches `ground_receiver/config.h` |
| | `CSN` | `GPIO 5` | VSPI CS (`SS`) | Matches `ground_receiver/config.h` |
| | `SCK` | `GPIO 18` | VSPI Clock | Hardware VSPI |
| | `MOSI` | `GPIO 23` | VSPI MOSI | Hardware VSPI |
| | `MISO` | `GPIO 19` | VSPI MISO | Hardware VSPI |
| | `IRQ` | *Not Connected* | Unused | Leave floating |
| **USB Cable** | Micro-USB / USB-C | PC USB Port | Serial COM (`115200`) | Streams telemetry to `UAV_GroundStation.exe` & forwards commands back over RF |
| **Status LED** | Onboard LED | `GPIO 2` | Activity LED | Flashes on every received RF packet from the UAV |

---

## 2. Flashing Both ESP32 Boards

### Option A: Arduino IDE
1. Install the **esp32** board package via *Boards Manager*.
2. Install these libraries via *Library Manager*:
   - **RF24** (by TMRh20) — required on **both** ESP32s
   - **Adafruit BMP280 Library** (by Adafruit) — required on UAV Transmitter
   - **DHT sensor library** (by Adafruit) — required on UAV Transmitter
   - *(MPU6050 and GY-271 use built-in drivers — no extra libraries needed!)*
3. Flash **`firmware/uav_transmitter/uav_transmitter.ino`** to the airborne UAV ESP32.
4. Flash **`firmware/ground_receiver/ground_receiver.ino`** to the Ground Station ESP32.

### Option B: PlatformIO (VS Code)
Open `firmware/platformio/` and run:
```bash
pio run -e uav_transmitter -t upload
pio run -e ground_receiver -t upload
```

---

## 3. Using `UAV_GroundStation.exe`

1. Plug your **Ground Station ESP32** into the PC via USB.
2. Double-click **`UAV_GroundStation.exe`**.
3. Click **`↻`** if needed, select your ESP32's **COM port** (default `115200` baud), and click **`Connect USB`**.
   - *(Or click **`Demo Flight`** to test the HUD, compass tape, charts, and CSV/TXT logging immediately without hardware.)*
4. **Recording CSV / TXT Telemetry Files:**
   - Choose **`CSV + TXT (Both)`**, **`CSV Only (.csv)`**, or **`TXT Only (.txt)`**.
   - Click **`● Record`** (or check **`Auto`** to record automatically on connect). Every packet is flushed immediately to disk inside `telemetry_logs/`.
   - Click **`Export...`** anytime to save the buffered session to a `.csv` or `.txt` file.
5. **Remote UAV Commands (Sent over NRF24L01+ ACK Payloads):**
   - **`Tare Alt`**: Zeros BMP280 relative altitude (`0.00 m AGL`).
   - **`Calib IMU`**: Re-zeros MPU6050 gyro/level biases (keep UAV flat & still).
   - **`Calib Mag`**: Starts a **10-second figure-8 hard-iron/soft-iron GY-271 calibration** on the UAV (rotate UAV smoothly through all 3 axes while `[CAL]` displays).
   - **`Set PA`** (`MIN` / `LOW` / `HIGH` / `MAX`): Live-switches NRF24L01+ transmit power on both ground and UAV radios.
   - **`Set Hz`**: Changes telemetry packet rate (`2 / 5 / 10 / 20 Hz`).

### CSV Telemetry Columns (35 Fields)
`LocalTime`, `Seq`, `EspUptime_ms`, `BMP_Temp_C`, `Pressure_hPa`, `Alt_ASL_m`, `Alt_AGL_m`, `VSpeed_ms`, `DHT_Temp_C`, `Humidity_pct`, `DewPoint_C`, `Ax_g`, `Ay_g`, `Az_g`, `Gx_dps`, `Gy_dps`, `Gz_dps`, `Roll_deg`, `Pitch_deg`, `Yaw_deg`, `Total_G`, `IMU_Temp_C`, `MagX_uT`, `MagY_uT`, `MagZ_uT`, `MagField_uT`, `Heading_deg`, `RF_LQI_pct`, `RF_RPD`, `RF_PA`, `BMP_OK`, `DHT_OK`, `MPU_OK`, `MAG_OK`, `Rate_Hz`

---

## 4. Rebuilding `UAV_GroundStation.exe`

```bat
ground_station\build.bat
```

---

## 5. NRF24L01+ PA+LNA & GY-271 Troubleshooting

- **NRF24L01+ fails to send or drops packets on desk:**
  1. Solder a **10 µF–100 µF electrolytic capacitor + 0.1 µF ceramic capacitor** directly across the NRF24 module's `VCC` and `GND` pins (or use an NRF24 5V→3.3V socket adapter). Inadequate decoupling is the #1 cause of NRF24 PA+LNA failures.
  2. When testing **< 2 meters apart**, keep PA level on **`LOW`** (default). Using `MAX` at close range saturates the receiver's LNA front-end; switch to **`HIGH`** or **`MAX`** outdoors.
  3. Always attach the SMA whip antenna before powering on a PA+LNA module.
- **GY-271 heading drifts or is offset:**
  - Keep the GY-271 away from LiPo power leads, ESCs, and brushless motors.
  - Click **`Calib Mag`** in `UAV_GroundStation.exe` and slowly rotate the UAV in a 3D figure-8 for 10 seconds to calibrate out airframe magnetic offsets.
  - Set `MAGNETIC_DECLINATION_DEG` in `firmware/uav_transmitter/config.h` for true North if desired.
- **COM port doesn't appear:** Install the **CP210x** or **CH340** USB-to-UART driver for your ESP32 DevKit and ensure your USB cable supports data (not charge-only).
