# ESP32 UAV Telemetry System (BMP280 + DHT11 + MPU6050 over Wi-Fi)

A complete wireless UAV telemetry system consisting of:
1. **ESP32 Onboard Firmware** (`firmware/esp32_uav_telemetry/`) — reads **BMP280** (barometric pressure, altitude, vertical speed, temperature), **DHT11** (ambient temperature & relative humidity), and **MPU6050** (6-axis accelerometer/gyroscope + complementary-filtered Roll/Pitch/Yaw & G-load) and streams real-time telemetry over **Wi-Fi (UDP & TCP)**.
2. **Windows Ground Control Station Executable** (`UAV_GroundStation.exe`) — standalone native Windows `.exe` with a dark cockpit dashboard, real-time Artificial Horizon, live multi-sensor plots, sensor health indicators, remote UAV commands (`TARE`, `CALIB`, `RATE`), built-in flight simulator, and **real-time CSV & TXT telemetry file logging**.

---

## Project Structure

```text
CubeSat/
├── UAV_GroundStation.exe                      # Standalone Windows Ground Station app (double-click to run)
├── README.md                                  # This setup, wiring, and usage guide
├── firmware/
│   ├── esp32_uav_telemetry/
│   │   ├── esp32_uav_telemetry.ino            # Arduino IDE sketch
│   │   ├── config.h                           # Wi-Fi mode/credentials, pins, sampling rates
│   │   └── mpu6050_driver.h                   # Built-in MPU6050 I2C driver (no external IMU library needed)
│   └── platformio/
│       └── platformio.ini                     # Optional PlatformIO project config
├── ground_station/
│   ├── build.bat                              # One-click rebuild script (uses Windows built-in csc.exe)
│   └── src/                                   # Full C# WinForms Ground Station source code
└── tools/
    └── esp32_wifi_emulator.py                 # Optional Python ESP32 Wi-Fi emulator for socket testing
```

---

## 1. Hardware Wiring Diagram (ESP32 DevKit v1)

Both **BMP280** and **MPU6050** share the same I2C bus (`GPIO21` / `GPIO22`) with distinct addresses (`0x76`/`0x77` vs `0x68`/`0x69`). The firmware auto-detects both primary and alternate I2C addresses.

| Sensor Module | Sensor Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **BMP280** *(I2C)* | `VCC` | `3.3V` | **Do NOT connect 5V** to bare 3.3V BMP280 modules |
| | `GND` | `GND` | Common ground |
| | `SDA` | `GPIO 21` | Shared I2C Data |
| | `SCL` | `GPIO 22` | Shared I2C Clock |
| | `CSB` *(if present)* | `3.3V` | Forces I2C mode (most breakout boards pull this high internally) |
| **MPU6050** *(I2C)* | `VCC` | `3.3V` | Works on 3.3V (or 5V on GY-521 with onboard regulator; 3.3V keeps I2C levels safe) |
| | `GND` | `GND` | Common ground |
| | `SDA` | `GPIO 21` | Shared I2C Data |
| | `SCL` | `GPIO 22` | Shared I2C Clock |
| | `AD0` | `GND` *(optional)* | `GND` = `0x68` (default), `3.3V` = `0x69` (both auto-detected) |
| **DHT11** *(1-Wire)* | `VCC` (`+`) | `3.3V` | Works reliably at 3.3V |
| | `GND` (`-`) | `GND` | Common ground |
| | `DATA` (`S`) | `GPIO 4` | If using a bare 4-pin DHT11 (not a 3-pin breakout module), add a **10 kΩ pull-up resistor** between `DATA` and `3.3V` |

> **Mounting tip:** Mount the MPU6050 flat on the UAV airframe (`+Z` pointing up, `+X` pointing forward) using foam tape or vibration-damping mounts. The firmware enables the MPU6050's 44 Hz hardware Digital Low-Pass Filter (DLPF) to suppress propeller vibration.

---

## 2. Flashing the ESP32 Firmware

### Option A: Arduino IDE
1. Install the **esp32** board package in Arduino IDE (*Boards Manager → search `esp32` by Espressif Systems*).
2. Open *Library Manager* and install these **2 libraries**:
   - **Adafruit BMP280 Library** (by Adafruit — accept dependencies when prompted)
   - **DHT sensor library** (by Adafruit — includes Adafruit Unified Sensor)
   - *(No MPU6050 library is required — `mpu6050_driver.h` is built in.)*
3. Open `firmware/esp32_uav_telemetry/esp32_uav_telemetry.ino`.
4. Review `config.h` if you want to customize the Wi-Fi SSID/password or switch between SoftAP and Router Station mode.
5. Select **Board: ESP32 Dev Module**, choose your COM port, and click **Upload**.
6. Open Serial Monitor at **115200 baud** to confirm sensor detection and Wi-Fi IP address.

### Option B: PlatformIO (VS Code)
1. Open the `firmware/platformio/` folder in VS Code with PlatformIO installed.
2. Click **Build & Upload** — PlatformIO automatically installs the required libraries and compiles `firmware/esp32_uav_telemetry/`.

---

## 3. Wi-Fi Connection Modes

Configure `WIFI_AP_MODE` in `firmware/esp32_uav_telemetry/config.h`:

- **Access Point Mode (`#define WIFI_AP_MODE true` — Default, Recommended for Field Flights):**
  - The ESP32 broadcasts its own Wi-Fi network:
    - **SSID:** `UAV_Telemetry_AP`
    - **Password:** `uav12345`
    - **ESP32 IP:** `192.168.4.1`
  - Connect your Windows laptop directly to `UAV_Telemetry_AP`, launch `UAV_GroundStation.exe`, keep IP `192.168.4.1`, and click **Connect Wi-Fi**.
- **Station Mode (`#define WIFI_AP_MODE false` — Lab / Router Wi-Fi):**
  - Set `STA_SSID` and `STA_PASSWORD` in `config.h`.
  - Check the ESP32's assigned IP in Serial Monitor (`115200 baud`) and enter that IP in `UAV_GroundStation.exe`.

### UDP vs TCP
- **Wi-Fi UDP (Port `4210`, Default):** Lowest latency for flying UAVs; automatically registers your laptop with the ESP32 via `HELLO` heartbeats and resumes instantly after signal dropouts.
- **Wi-Fi TCP (Port `4211`):** Guaranteed in-order packet delivery with automatic reconnect.

---

## 4. Using `UAV_GroundStation.exe`

Double-click **`UAV_GroundStation.exe`** — no Python or runtime installation is needed on Windows 10/11.

### Quick Test Without Hardware
- Click **Demo Flight** in the top toolbar to run the built-in realistic flight simulator (takeoff, banked turns, climb/descent, BMP280/DHT11/MPU6050 data) and test live charts, artificial horizon, and CSV/TXT recording immediately.
- Or run `python tools/esp32_wifi_emulator.py` in a terminal, enter IP `127.0.0.1` in `UAV_GroundStation.exe`, and click **Connect Wi-Fi** to test over real UDP/TCP sockets.

### Saving Telemetry to CSV & TXT Files
1. Choose your desired log format in the second toolbar:
   - **`CSV + TXT (Both)`** — saves simultaneous machine-readable `.csv` and human-readable `.txt` files.
   - **`CSV Only (.csv)`** — standard comma-separated values for Excel, MATLAB, or Python pandas.
   - **`TXT Only (.txt)`** — fixed-width aligned flight log table with a session header and end-of-flight summary (min/max altitude AGL, peak G-load, duration, averages).
2. Click **`● Start Recording`** (or check **`Auto-Log`** to begin recording automatically on connect). Every received packet is flushed to disk immediately so no data is lost if power drops.
3. Click **`Export CSV/TXT...`** at any time to save the entire buffered session (even if live recording was not turned on beforehand).
4. Click **`Open Folder`** to jump directly to your saved `telemetry_logs/` files.

### CSV Telemetry Columns (27 Fields)
`LocalTime`, `Seq`, `EspUptime_ms`, `BMP_Temp_C`, `Pressure_hPa`, `Alt_ASL_m`, `Alt_AGL_m`, `VSpeed_ms`, `DHT_Temp_C`, `Humidity_pct`, `DewPoint_C`, `Ax_g`, `Ay_g`, `Az_g`, `Gx_dps`, `Gy_dps`, `Gz_dps`, `Roll_deg`, `Pitch_deg`, `Yaw_deg`, `Total_G`, `IMU_Temp_C`, `RSSI_dBm`, `BMP_OK`, `DHT_OK`, `MPU_OK`, `Rate_Hz`

### Remote UAV Commands (Ground Station → ESP32)
| Button | Command Sent | Effect on ESP32 |
| :--- | :--- | :--- |
| **Tare Alt** | `TARE` | Sets current BMP280 barometric altitude as `0.00 m AGL` |
| **Calib IMU** | `CALIB` | Re-zeros MPU6050 gyro biases and level Roll/Pitch/Yaw *(keep UAV still & level)* |
| **Set Hz** | `RATE:<1..25>` | Changes live Wi-Fi telemetry transmission rate (default `10 Hz`) |

---

## 5. Wi-Fi Telemetry Packet Format

Each packet is a newline-delimited JSON line (~250 bytes):

```json
{"seq":42,"ms":4200,"bmp_t":25.41,"pres":1011.84,"alt":12.15,"agl":0.05,"vs":0.02,"dht_t":25.0,"hum":52.0,"ax":0.004,"ay":-0.011,"az":1.001,"gx":0.10,"gy":-0.05,"gz":0.01,"roll":0.42,"pitch":-0.21,"yaw":0.05,"g":1.00,"imu_t":28.60,"rssi":-46,"ok":7,"rate":10}
```

Sensor health bitmask (`ok`): `bit 0 = BMP280`, `bit 1 = DHT11`, `bit 2 = MPU6050` (`7` = all sensors healthy).

---

## 6. Rebuilding `UAV_GroundStation.exe`

If you modify any file in `ground_station/src/`, simply run:

```bat
ground_station\build.bat
```

It compiles using Windows' built-in `.NET Framework 4.x` C# compiler (`csc.exe`) with zero external dependencies.

---

## 7. Troubleshooting

- **Windows Firewall popup:** When connecting over Wi-Fi UDP for the first time, allow `UAV_GroundStation.exe` on **Private networks** so UDP port `4210` packets from the ESP32 are not blocked.
- **BMP280 shows fault (`✕ BMP280`):** Verify `3.3V` power and `SDA=GPIO21`, `SCL=GPIO22`. Some purple GY-BMP280 boards require `CSB` tied to `3.3V` for I2C mode.
- **DHT11 shows fault (`✕ DHT11`):** DHT11 updates every 2 seconds. Confirm data pin is on `GPIO4` and that a `10 kΩ` pull-up resistor to `3.3V` is present on bare 4-pin sensors.
- **MPU6050 shows fault (`✕ MPU6050`):** Confirm `SDA=GPIO21`, `SCL=GPIO22`, and common `GND`. The driver auto-detects both `0x68` and `0x69` as well as common MPU6050-compatible chips.
- **No data in UDP mode:** Verify your laptop is connected to `UAV_Telemetry_AP` and has an IP in `192.168.4.x`, or switch to **Wi-Fi TCP** (`192.168.4.1:4211`) to verify link connectivity.
