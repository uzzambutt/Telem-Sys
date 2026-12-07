# CubeSat v2 Telemetry & Mission Control System

A standalone, magnetometer-free CubeSat flight telemetry stack engineered for **maximum ESP32 radio range**, **zero effective telemetry loss**, and **silky 60 FPS flight-display smoothness**.

> Completely isolated inside `cubesat_v2/` — leaves the original UAV codebase in the parent folder untouched.

---

## Key Upgrades in CubeSat v2

| Pillar | How CubeSat v2 Achieves It |
| :--- | :--- |
| **Longer Range** | Locks ESP-NOW explicitly to Espressif **Long Range (LR) 250 kbps PHY** (`WIFI_PROTOCOL_LR` + `WIFI_PHY_RATE_LORA_250K`), **+20 dBm** TX power, **zero Wi-Fi modem sleep** (`WIFI_PS_NONE`), and fixed **Channel 1** (`2412 MHz`). Up to **~2×–3×** the line-of-sight range of standard 1 Mbps ESP-NOW with zero external radio wiring. |
| **Zero Link Loss (3× FEC)** | Every 172-byte RF frame carries a **3-sample sliding window** `[seq-2, seq-1, seq]` protected by **CCITT CRC-16**. If 1 or 2 consecutive RF packets fade mid-air, the Ground Receiver ESP32 automatically unpacks and emits the missing samples in exact chronological order (`0%` effective sample loss) while logging real RSSI (dBm), raw RF LQI (%), and cumulative `FEC Healed` recoveries. Ground-to-CubeSat commands transmit in a **4× burst** with `cmdId` deduplication. |
| **Smoother Telemetry (60 FPS)** | Onboard **100 Hz MPU6050 fusion** (44 Hz hardware DLPF + high-pass **RMS airframe vibration** monitor), **25 Hz BMP280** feeding a **2-state 1D Kalman Filter** (`KalmanBaro`) for smooth Altitude AGL & Vertical Speed, **15 Hz default RF downlink** (`2–20 Hz` live configurable), and a **60 FPS (`16 ms`) interactive 3D 1U CubeSat ADCS visualizer** + live **ESP-NOW RF Spectrum & Colored Spectrogram Waterfall** inside `CubeSat_GroundStation.exe`. |
| **No Magnetometer** | GY-271 / HMC5883L / QMC5883L is completely removed from firmware, RF packets, GUI, and flight logs. The Ground Station displays relative gyro yaw (`REL YAW`), full 3D attitude rates (`|ω|`), and supports arbitrary 3D MPU6050 mounting (`CAL ADCS`, `SET NOSE`, `ROT 90°`) persisted in ESP32 NVS flash (`csat_imu`). |

---

## Folder Structure

```text
cubesat_v2/
├── CubeSat_GroundStation.exe        # Standalone Windows 60 FPS Mission Control GUI (.NET 4.x)
├── README.md                        # This guide (wiring, flashing, calibration, logging)
├── firmware/
│   ├── cubesat_tx/                  # Flash onto Airborne CubeSat ESP32
│   │   ├── cubesat_tx.ino           # 100Hz IMU + 25Hz Kalman BMP280 + DHT11 + ESP-NOW LR-250K + 3x FEC
│   │   ├── config.h                 # Channel, TX power, pins, I2C 100 kHz, default 15 Hz rate
│   │   ├── cubesat_protocol.h       # Packed 54B sample, 172B 3x FEC frame, 14B command, CRC-16
│   │   ├── kalman_baro.h            # 2-state constant-velocity 1D Kalman filter (AGL + V-Speed)
│   │   └── mpu6050_driver.h         # 100 Hz self-contained MPU6050 driver + 3D Rodrigues + RMS Vib
│   ├── ground_rx/                   # Flash onto Ground Station ESP32 (USB bridge, no wiring)
│   │   ├── ground_rx.ino            # 4-slot RX ring queue + 3x FEC auto-healer + 4x cmd burst
│   │   ├── config.h                 # Matching LR-250K channel/baud settings
│   │   └── cubesat_protocol.h       # Shared protocol header
│   └── platformio/
│       └── platformio.ini           # Dual-environment PlatformIO config (cubesat_tx, ground_rx)
└── ground_station/
    ├── build.bat                    # One-click zero-dependency Windows build (built-in csc.exe)
    └── src/
        ├── Program.cs               # HiDPI init, --selftest, --smoke-gui screenshot mode
        ├── MainForm.cs              # CSAT-02 Mission Operations Center (AOS/LOS, MET/UTC, TC deck)
        ├── RfWaterfallControl.cs    # Live ESP-NOW 2412 MHz RF Spectrum + Colored Waterfall + FEC ticks
        ├── CubeSat3DControl.cs      # Interactive 60 FPS 3D 1U CubeSat ADCS Wireframe (drag to orbit)
        ├── TelemetryChart.cs        # Hairline scientific telemetry plots + FEC timeline markers
        ├── TelemetryPacket.cs       # JSON parser + 32-column CSV / aligned TXT formatter
        ├── TelemetryLogger.cs       # Thread-safe real-time flushed CSV & TXT flight recorder
        ├── SerialReceiver.cs        # Non-resetting (DTR=false, RTS=false) USB serial reader
        └── MissionSimulator.cs      # Built-in CubeSat simulated pass generator (with 3x FEC fades)
```

---

## Hardware Wiring Schematic

### 1. Airborne CubeSat ESP32 (`firmware/cubesat_tx`)

Only **3 sensors** — BMP280, MPU6050, and DHT11 (no magnetometer, no external RF wiring):

| Sensor / Module | Sensor Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **BMP280** (Barometer) | `VCC` | `3V3` | 3.3V only (do not feed 5V) |
| | `GND` | `GND` | Common ground |
| | `SDA` | `GPIO 21` | Shared I²C bus (`100 kHz`) |
| | `SCL` | `GPIO 22` | Shared I²C bus (`100 kHz`); auto-detects `0x76` or `0x77` |
| **MPU6050** (6-Axis IMU) | `VCC` | `3V3` | 3.3V clean rail |
| | `GND` | `GND` | Common ground |
| | `SDA` | `GPIO 21` | Shared I²C bus (`100 kHz`) |
| | `SCL` | `GPIO 22` | Shared I²C bus (`100 kHz`); auto-detects `0x68`/`0x69` + clones |
| **DHT11** (Temp & Hum) | `VCC` | `3V3` | 3.3V rail |
| | `GND` | `GND` | Common ground |
| | `DATA` | `GPIO 4` | Add a `10 kΩ` pull-up to `3V3` if using a bare 4-pin DHT11 |
| **Status LED** | Built-in | `GPIO 2` | Slow blink (`500 ms`) = all 3 sensors + RF OK; fast (`140 ms`) = fault |

> **Battery Power Warning (Prevent I²C Brownouts!)**
> Never feed a raw 1S LiPo (`3.7–4.2 V`) into the ESP32 `VIN` pin — the onboard AMS1117 regulator drops `~1.1–1.2 V`, starving the 3.3 V bus to `~2.7 V` and causing random BMP280/MPU6050 I²C NACK faults.
> - **Best**: Use a **5 V boost converter / 5 V BEC** into `VIN` (or a **3.3 V buck-boost / ultra-low-dropout regulator** into `3V3`), and place a `100 µF–470 µF` capacitor across `3V3`–`GND` to absorb ESP-NOW `+20 dBm` TX current spikes (`~350 mA`).
> - If testing directly from a regulated `3.3–3.4 V` supply on the `3V3` pin, verify the rail stays `>= 3.2 V` during RF transmission and never exceed `3.6 V` on `3V3`.

### 2. Ground Station Receiver ESP32 (`firmware/ground_rx`)

- **Zero jumper wires required.** Plug the second ESP32 directly into your Windows PC via a data-capable USB cable.
- Built-in LED (`GPIO 2`) flashes brightly on every received ESP-NOW LR-250K packet.

---

## Flashing the Firmware

Compatible with **Arduino ESP32 Core 2.x, 3.0–3.2, and 3.3+ (ESP-IDF 5.5)**.

### Option A: Arduino IDE
1. Install libraries via **Library Manager** (needed only for `cubesat_tx`; `ground_rx` needs **no** external libraries):
   - **Adafruit BMP280 Library** (by Adafruit)
   - **DHT sensor library** (by Adafruit)
2. Open `cubesat_v2/firmware/cubesat_tx/cubesat_tx.ino`, select board **ESP32 Dev Module**, and click **Upload** to the CubeSat ESP32.
3. Open `cubesat_v2/firmware/ground_rx/ground_rx.ino` and click **Upload** to the Ground Station ESP32.

### Option B: PlatformIO
```bash
cd cubesat_v2/firmware/platformio
pio run -e cubesat_tx -t upload
pio run -e ground_rx -t upload
```

> Both sketches use **Channel 1** and **LR-250K** (`ESPNOW_LONG_RANGE_250K = true`). If you change either constant in `config.h`, update it identically on both ESP32s.

---

## Running the Ground Station (CSAT-02 Mission Operations Center)

Double-click **`cubesat_v2/CubeSat_GroundStation.exe`** (no installation or Python required).

1. **Test immediately without hardware**: Click **`SIM`** in the top bar to start a simulated CubeSat pass (`15 Hz` telemetry, live colored **ESP-NOW 2412 MHz RF Spectrum + Scrolling Waterfall** with `FEC` fade bands, and **60 FPS 3D 1U CubeSat** attitude — drag with the mouse to orbit the camera, double-click to reset).
2. **Connect live hardware**: Plug in the Ground Receiver ESP32, click **`R`**, choose its `COM` port, and click **`CONNECT`**. Watch the top **`● AOS`** badge lock in green and **`BMP ●  DHT ●  MPU ●`** confirm all 3 sensors.
3. **Aligning Arbitrary MPU6050 Mounting** (flat, sideways, or upside-down):
   - Place the CubeSat level on the pad and click **`CAL ADCS`** (locks the 3D Rodrigues gravity plane + gyro biases so Roll/Pitch = `0.0°`).
   - Tilt the CubeSat's **true `+X` nose UP ~25°–35°** and click **`SET NOSE`** (auto-detects forward axis in full 360° and saves to ESP32 flash), OR click **`ROT 90°`** to step horizontal alignment in 90° increments.
4. **Telecommand (TC) Uplink Deck** (transmitted in 4× RF bursts):
   - **`TARE`**: Zero Kalman Altitude AGL (`0.00 m`) at the launch pad.
   - **`TX PWR` (`MAX / HIGH / LOW / MIN` + `SET`)**: Adjusts TX power on both Ground and CubeSat (`MAX = +20 dBm`).
   - **`RATE` (`5 / 10 / 15 / 20` + `SET`)**: Live downlink sample rate.
5. **Real-Time Flight Recorder (`RECORDER / CSV + TXT`)**:
   - Select **`CSV + TXT`**, **`CSV Only`**, or **`TXT Only`** and click **`● REC`** (or check **`AUTO AOS`** to start recording automatically on connect).
   - Every sample is flushed immediately to `cubesat_logs/cubesat_telemetry_YYYY-MM-DD_HH-mm-ss.{csv,txt}` so no flight data is lost even if power drops.

### Rebuilding `CubeSat_GroundStation.exe`

```cmd
cd cubesat_v2\ground_station
build.bat
```

### Automated Verification Flags

- `CubeSat_GroundStation.exe --selftest <logDir>` — Headless test of JSON parsing, 32-column CSV & TXT summary logging, FEC continuity, and all 7 uplink commands.
- `CubeSat_GroundStation.exe --smoke-gui <out.png>` — Launches the real WinForms GUI in Demo mode and saves a HiDPI screenshot for visual verification.

---

## 32-Column CSV Telemetry Schema

```text
LocalTime,Seq,EspUptime_ms,BMP_Temp_C,Pressure_hPa,Alt_ASL_m,Alt_AGL_m,VSpeed_ms,
DHT_Temp_C,Humidity_pct,DewPoint_C,Ax_g,Ay_g,Az_g,Gx_dps,Gy_dps,Gz_dps,
Roll_deg,Pitch_deg,Yaw_deg,Total_G,Vib_RMS_g,IMU_Temp_C,
RF_LQI_pct,RF_RSSI_dBm,FEC_Healed,FEC_Total,RF_TX_PWR,BMP_OK,DHT_OK,MPU_OK,Rate_Hz
```
