# IMU, Magnetometer & Sensor Driver Glitch-Prevention Playbook

Proven embedded sensor patterns verified on live ESP32 + BMP280 + DHT11 + MPU6050 + GY-271 hardware.

---

## 1. MPU6050: Full 3D Arbitrary-Orientation Auto-Zero & 360° Side/Nose Alignment

### Glitches to Never Repeat
1. **Library Version Hell & Clone `WHO_AM_I` Rejection:** Third-party MPU6050 Arduino libraries conflict constantly (`I2Cdev.h` missing, mismatched APIs) and reject common MPU6050 clones. Write a self-contained direct `<Wire.h>` driver that probes `0x68` and `0x69` and accepts `WHO_AM_I` in `{0x68, 0x69, 0x70, 0x71, 0x72, 0x98}`. Always enable the 44 Hz hardware DLPF (`REG_CONFIG = 0x03`) to suppress UAV propeller vibration.
2. **Naive Euler Angle Subtraction (`roll - rollOffset`):** Breaks completely if the chip is mounted 90° vertical, sideways, or upside-down (causes axis cross-coupling, inverted signs, and gimbal lock).
3. **Inverted Pitch Sign Convention:** On standard `+X` forward, `+Y` left, `+Z` up mounting:
   - Lifting the **nose (`+X`) UP** increases `ax > 0` (`+sin θ`) and gives negative Y gyro (`gy < 0`).
   - Using `atan2f(-ax, ...)` + `pitch + gy * dt` makes nose-up produce **negative pitch**, sending the artificial horizon arrow into the brown ground!
   - **Verified Aviation Fix:** Pair **`accelPitch = atan2f(ax, sqrtf(ay*ay + az*az))`** with **`pitch = alpha * (pitch - gy * dt) + (1 - alpha) * accelPitch`** (so nose UP → `+pitch` into BLUE SKY; nose DOWN → `-pitch` toward BROWN GROUND; accel and gyro agree 100%).
4. **Gravity Alone Cannot Detect Horizontal Yaw (Side vs. Front Mounting):** Gravity points strictly vertical (`+Z`), which is invariant under rotation around Z. You MUST compose a horizontal yaw rotation `R_z(yawOffset)` with the gravity-leveling matrix `R_level`.

### Verified Exact 3×3 Mounting Rotation (`R_mount = R_z(yawOffset) · R_level`)

1. **Leveling Matrix `R_level`** (computed on startup / `Cal IMU` from 250 stationary samples of normalized raw gravity `u = (ux, uy, uz)`):
   - If `uz < -0.9995f` (mounted upside-down): proper right-handed 180° X-rotation `diag(1, -1, -1)` (`det = +1`!).
   - Otherwise (`f = 1 / (1 + uz)`):
     ```cpp
     R_level = [ 1 - f*ux*ux,  -f*ux*uy,    -ux ]
               [ -f*ux*uy,     1 - f*uy*uy, -uy ]
               [ ux,           uy,           uz ]
     ```
2. **Horizontal Nose/Side Alignment (`Set Nose` & `Rot 90°`, Persisted in ESP32 NVS Flash via `<Preferences.h>`):**
   - **`Set Nose` (`alignNoseFromPitchUp`)**: After level zeroing, user tilts the UAV's true nose UP ~25°–35° once. Apply `_rLevel` to measured accel to get horizontal vector `(aLx, aLy)`. Require `hypot(aLx, aLy) >= 0.20f` (~12° minimum tilt so accidental flat clicks don't corrupt calibration). Compute:
     ```cpp
     psiDeg = -atan2f(aLy, aLx) * 57.2957795f;
     ```
     Combine `R_mount = R_z(psiDeg) * R_level` and save `yaw_off` to ESP32 NVS (`Preferences`).
   - **`Rot 90°`**: Steps `yawOffsetDeg` through `0° → 90° → 180° → 270°` live and saves to NVS.
3. **Rotate BOTH Accel and Gyro by `R_mount` on Every 50 Hz Tick:**
   - Rotating both vectors keeps gyro rates aligned with the accelerometer angles at all 360° horizontal and 3D mounting orientations.
   - Always use shortest-angle wrap (`±180°`) for roll error in the complementary filter and reduce accel blend weight (`alpha = 0.995`) when `totalG` is outside `0.65g–1.35g` during high-G maneuvers.

---

## 2. GY-271 Magnetometer: Dual-Chip `QMC5883L` vs. `HMC5883L` Trap

90% of modern GY-271 boards contain a **`QMC5883L` (`0x0D`)**, while classic boards contain a Honeywell **`HMC5883L` (`0x1E`)**. They have completely different registers, endianness, axis ordering, and scale factors!

| Property | `QMC5883L` (Modern GY-271) | `HMC5883L` (Classic GY-271) |
| :--- | :--- | :--- |
| **I2C Address** | `0x0D` | `0x1E` |
| **Init / ID Check** | Soft reset `0x0A=0x80`, `0x0B=0x01`, `0x09=0x1D` (Cont, 200 Hz, ±8G, 512 OSR) | Verify `0x0A..0x0C == 'H','4','3'`; `0x00=0x74`, `0x01=0x20` (±1.3G), `0x02=0x00` |
| **Data Reg & Order** | `0x00..0x05`, **little-endian `X, Y, Z`** | `0x03..0x08`, **big-endian `X, Z, Y`** *(Z before Y!)* |
| **Scale to µT** | `raw / 30.0f` (`3000 LSB/G`) | `raw / 10.9f` (`1090 LSB/G`) |

- **Always auto-detect `0x0D` first, then fall back to `0x1E`** in a self-contained header, and report which chip was found (`QMC5883L` vs. `HMC5883L`).
- **Always apply tilt compensation** using live MPU6050 Roll & Pitch (raw 2D `atan2(my, mx)` swings 30°–60° when the UAV banks!).
- **Support non-blocking 10-second figure-8 calibration (`MAGCAL`)** tracking `min/max` on X, Y, Z inside the normal `update()` loop so telemetry never pauses during calibration.

---

## 3. BMP280, DHT11 & ESP32 Arduino Core 2.x/3.x I2C/Network Guards

1. **ESP32 Core 3.x `Wire.requestFrom` Overload Ambiguity:** Never call `Wire.requestFrom((int)addr, 14, (int)true)`. Always cast strictly to **`Wire.requestFrom((uint8_t)addr, (uint8_t)14)`** — zero warnings/errors across AVR, ESP32 Core 2.x, and ESP32 Core 3.x.
2. **BMP280 Dual Address & Launchpad Tare:** Auto-probe `0x76` then `0x77`, configure `SAMPLING_X16` pressure + `FILTER_X16` IIR (suppresses propwash), average 10 startup samples for `baseAltM`, and compute exponentially smoothed vertical speed `vspeedMs`.
3. **Non-Blocking DHT11 Polling:** DHT11 has a ~2-second hardware minimum interval. Poll only every `2000 ms`, cache the last valid temperature/humidity, and mark unhealthy only after `10000 ms` of stale/NaN reads.
4. **Never Halt in `while(1)` on Sensor Failure:** Flag a bit in `sensorMask` (`BMP`, `DHT`, `MPU`, `MAG`), sanitize floats (`isnan`/`isinf` → `0.0f` so JSON never breaks), and retry sensor initialization every `4000 ms`.
5. **ESP32 Core 3.x `WiFiServer`:** Guard `tcpServer.accept()` (`ESP_ARDUINO_VERSION_MAJOR >= 3`) vs. `tcpServer.available()` (Core 2.x).
