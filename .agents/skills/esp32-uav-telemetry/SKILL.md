---
name: esp32-uav-telemetry
description: >-
  Build, verify, and troubleshoot glitch-free ESP32 UAV/CubeSat telemetry
  systems (BMP280, DHT11, MPU6050, GY-271 over ESP-NOW, NRF24L01+, or Wi-Fi)
  with standalone Windows C# Ground Station executables and CSV/TXT flight
  logging. Encodes proven fixes for ESP32 Core 2.x/3.x breaks, GY-271
  QMC5883L/HMC5883L mismatches, 3D IMU auto-zeroing & sideways mounting,
  pitch/roll sign inversions, NRF24 floating-MISO SPI faults, LiPo/AMS1117
  I2C NACK brownouts, and Windows HiDPI/csc.exe GUI glitches.
---

# ESP32 UAV Telemetry & Glitch-Prevention Engineering

## Overview

This skill packages proven hardware, firmware, RF, power, sensor-orientation, and Windows desktop Ground Station engineering patterns — specifically capturing every real-world glitch encountered building ESP32 UAV/CubeSat telemetry systems and the exact verified fixes so future builds work cleanly on the first run.

Use this skill whenever you are:
- Designing or modifying ESP32 airborne telemetry transmitters and/or ESP32 USB ground bridge receivers (ESP-NOW Long Range, NRF24L01+ PA+LNA, or Wi-Fi).
- Writing or debugging drivers for **BMP280**, **DHT11**, **MPU6050**, or **GY-271** (`QMC5883L` / `HMC5883L`) sensors, including arbitrary 3D / sideways mounting and pitch/roll sign conventions.
- Diagnosing live hardware faults (`I2C TRANSACTION FAILED / NACK`, NRF24 `rf_ok:false` / `0x00` / `0x7F` / `0xFF`, LiPo power sags, brownouts, or COM port resets).
- Building, updating, or visually verifying a standalone Windows Ground Station `.exe` (`.NET Framework` C# 5 via `csc.exe`) with real-time HUD, scrolling charts, and CSV/TXT logging.

## Dependencies

- **`uv`** (`C:\Users\uzzam\.gemini\config\plugins\science\skills\uv\SKILL.md`): Required to run `scripts/telemetry_helper.py` cleanly via `uv run` (never invoke bare `python` or `python3`). Check `uv` availability first if `uv` is not on `PATH`.

## Quick Start

Verify 3D IMU sideways mounting math before flashing firmware:
```bash
uv run .agents/skills/esp32-uav-telemetry/scripts/telemetry_helper.py verify-imu \
  --roll-mount 0 --pitch-mount 0 --yaw-mount 90 \
  --test-pitch 30 --test-roll 20 \
  --output imu_check.json
```

Diagnose NRF24L01+ SPI failure readings from Ground Station serial logs:
```bash
uv run .agents/skills/esp32-uav-telemetry/scripts/telemetry_helper.py diagnose-rf \
  --link nrf24 \
  --spi-readings "0x00:0x00:0x00,0x00:0x7F:0x7F,0xFF:0xFF:0xFF" \
  --output rf_diag.json
```

Check battery/BEC power safety & AMS1117 dropout risk before connecting hardware:
```bash
uv run .agents/skills/esp32-uav-telemetry/scripts/telemetry_helper.py check-power \
  --source-volts 3.9 --target-pin vin --chemistry lipo1s --tx-power-dbm 20 \
  --output power_check.json
```

Validate generated CSV and TXT flight telemetry logs:
```bash
uv run .agents/skills/esp32-uav-telemetry/scripts/telemetry_helper.py validate-logs \
  --csv telemetry_logs/uav_telemetry.csv \
  --txt telemetry_logs/uav_telemetry.txt \
  --expected-cols 35 --max-rows 50000 \
  --output log_validation.json
```

## Utility Scripts

All programmatic verification lives in `scripts/telemetry_helper.py` (Python stdlib only; writes structured JSON to `--output` and keeps stdout concise).

### 1. `verify-imu`
Mathematically validates the 3D Rodrigues gravity-leveling matrix (`R_level`) composed with horizontal nose alignment (`R_z`), checking `det(R) = +1`, orthogonality, exact zeroing at rest, aviation pitch/roll signs (nose up → `+pitch` toward sky, nose down → `-pitch` toward ground), and gyro-axis agreement for any mounting angle (upright, upside-down, ±90° vertical, left/right side, or crooked).
- `--roll-mount`, `--pitch-mount`, `--yaw-mount` *(required floats, degrees)*: Simulated physical mounting rotation of the IMU chip relative to the UAV airframe.
- `--test-pitch`, `--test-roll` *(required floats, degrees)*: Simulated aircraft maneuver after alignment.
- `--output` *(required)*: Output JSON file path.

### 2. `diagnose-rf`
Interprets NRF24L01+ raw SPI diagnostic triplets (`status:cfg:aw`) or audits ESP-NOW configuration for Arduino ESP32 Core 2.x/3.x pitfalls, outputting root causes, hardware checks (including the `D23↔D19` SPI loopback test), and recommended fixes/fallbacks.
- `--link` *(required)*: `nrf24` or `espnow`.
- `--spi-readings` *(optional)*: Comma-separated `status:cfg:aw` hex triplets (e.g., `"0x00:0x00:0x00,0x00:0x7F:0x7F,0xFF:0xFF:0xFF"`).
- `--adapter-board` *(flag)*: Set when using an 8-pin NRF24 5V→3.3V socket adapter board.
- `--esp-core-major` *(optional int, `2` or `3`)*: Target Arduino ESP32 core major version.
- `--output` *(required)*: Output JSON file path.

### 3. `check-power`
Evaluates power rail safety and brownout/NACK risk against ESP32 DevKit AMS1117 dropout (~1.2V), sensor absolute max limits (`MPU6050 3.46V`, `ESP32/BMP280/GY-271 3.6V`), LiPo safe discharge floor (`≥3.5V`), and radio TX current spikes.
- `--source-volts` *(required float)*: Measured open/resting supply voltage.
- `--target-pin` *(required)*: `vin` (`5V` pin) or `3v3` (direct `3.3V` rail).
- `--chemistry` *(required)*: `lipo1s`, `lipo2s`, `lipo3s`, `usb`, `bec5v`, or `aa`.
- `--tx-power-dbm` *(required float)*: Radio TX power (e.g., `20`, `14`, `8`).
- `--output` *(required)*: Output JSON file path.

### 4. `validate-logs`
Audits recorded `.csv` and/or `.txt` telemetry logs for column-count consistency, NaN/Inf/malformed numbers, packet sequence drops, sensor health bit sanity, physical range checks, and aligned TXT banner/summary presence.
- `--csv` *(optional)*: Path to `.csv` telemetry file.
- `--txt` *(optional)*: Path to `.txt` flight log file. (At least one of `--csv` or `--txt` required.)
- `--expected-cols` *(required int)*: Expected CSV column count (e.g., `35` for ESP-NOW + GY-271).
- `--max-rows` *(required int)*: Explicit row scan cap (no silent truncation).
- `--output` *(required)*: Output JSON file path.

## Reference Playbooks

Read the relevant reference file before editing firmware, diagnosing hardware, or changing the Windows `.exe` GUI:

1. **[references/hardware_rf_power_troubleshooting.md](references/hardware_rf_power_troubleshooting.md)** — NRF24L01+ PA+LNA SPI faults (`0x00`/`0x7F`/`0xFF`), `D23↔D19` loopback test, 8-pin adapter `5V` trap, zero-config ESP-NOW Long Range architecture & Core 2.x/3.x callback guards, and LiPo/AMS1117 `I2C NACK` brownout prevention.
2. **[references/imu_sensor_drivers_playbook.md](references/imu_sensor_drivers_playbook.md)** — Self-contained MPU6050 3D Rodrigues auto-zero + persistent NVS 360° `Set Nose` / `Rot 90°`, verified aviation pitch/roll sign math, dual-chip GY-271 (`QMC5883L` vs `HMC5883L`) auto-detect + tilt compensation, non-blocking DHT11, and BMP280/I2C Core 3.x safety.
3. **[references/windows_ground_station_playbook.md](references/windows_ground_station_playbook.md)** — Offline `.NET Framework 4.x csc.exe` (C# 5) build rules, `FormatException` trap, `SerialPort` DTR/RTS reset prevention, UDP `SO_REUSEADDR` localhost collision fix, `CS0016` locked `.exe` handling, 150% HiDPI WinForms layout rules, and mandatory `--selftest` + `--smoke-gui` screenshot visual verification.

## Pre-Delivery Glitch-Prevention Gate

Before telling the user a change is done:
1. **Firmware changes**: Audit Arduino ESP32 Core 2.x & 3.x guards (`Wire.requestFrom((uint8_t)addr, (uint8_t)n)`, `esp_now` recv/send callback signatures, `peerInfo.channel = 0`, `portMUX_TYPE` Core-0→Core-1 handoff); run `verify-imu` if any orientation/axis math changed.
2. **Power or RF advice**: Run `check-power` or `diagnose-rf` on the user's reported numbers/logs and always surface hardware safety risks explicitly (never silently let a user feed >3.6V into `3V3` or mix USB + direct `3V3` battery).
3. **Windows `.exe` GUI / logger changes**: Compile with `csc.exe`, run `--selftest` + `validate-logs`, and capture + visually inspect a `--smoke-gui <png>` screenshot to verify zero clipping at 125%–150% Windows DPI. If `CS0016` occurs because the user has the `.exe` open, ask them to close it rather than forcibly killing their desktop window.

## Rate Limiting

Not applicable — all scripts and checks run locally with no external web API requests.

## Common Mistakes

1. **Ignoring `0x7F` or alternating `0x00`/`0xFF` on NRF24 SPI diagnostics:** `0x7F` (`01111111`) is capacitive crosstalk from `MOSI` onto an undriven floating `MISO` wire, and solid `0xFF` often means `MISO` is plugged into idle-HIGH `IRQ` (Pin 8). Always run the 10-second `D23 ↔ D19` loopback check before blaming the ESP32.
2. **Feeding 3.7V–4.2V 1S LiPo into `VIN` (causes `I2C NACK` via AMS1117 ~1.2V dropout) OR directly into `3V3` (exceeds `3.46V–3.6V` abs-max or destroys cell if drained to 3.3V):** Always regulate (`5V` boost/BEC → `VIN`, or `3.3V` buck-boost/LDO → `3V3`, or emergency `1N4007` series diode on a 3.8–4.0V cell with USB unplugged).
3. **Subtracting Euler angles for arbitrary IMU orientation or flipping only accel pitch without flipping gyro pitch:** Naive angle subtraction breaks on vertical/upside-down/sideways mounts, and opposing accel/gyro signs cause complementary-filter fighting. Always use `R_mount = R_z(yawOffset) · R_level` on **both** accel and gyro, and keep `atan2(+ax)` paired with `pitch - gy*dt`.
4. **Shipping a WinForms `.exe` without a live HiDPI screenshot check:** C# 5 `string.Format` rejects `{0,+6:F1}` at runtime (`FormatException`), fixed pixel buttons/pills clip text at 150% DPI, and `Label` converts `&` into mnemonics unless `UseMnemonic = false`. Always verify with `--selftest` and inspect a `--smoke-gui` PNG before delivery.
