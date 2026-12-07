# Hardware, RF & Power Troubleshooting Playbook

Every real-world RF, SPI, and power-rail glitch encountered and resolved on ESP32 UAV telemetry hardware.

---

## 1. NRF24L01+ PA+LNA SPI Failure Diagnosis (`rf_ok: false`)

When the UAV transmits fine (`ack=0, fail=N`) and the Ground Station reports `rf_ok: false`, add a raw 1 MHz SPI probe reading `CONFIG (0x00)` and `SETUP_AW (0x03)` while capturing `STATUS` on the first shifted byte.

### SPI Register Signature Matrix

| Observed `(status, cfg, aw)` | Electrical Meaning | Root Cause & Exact Fix |
| :--- | :--- | :--- |
| **`0x00, 0xFF, 0xFF`** *(with `D23↔D19` jumpered)* | **ESP32 SPI Loopback PASS** | `MOSI (23)` echoed `0x00` then `0xFF` directly into `MISO (19)`. Proves ESP32 board & firmware SPI are 100% working — fault is strictly external wiring, power, or the NRF24 module. |
| **Alternating `0x00` ↔ `0xFF` and/or `0x7F`** | **Floating `MISO` + Capacitive Crosstalk** | `0x7F` (`01111111`) is `MOSI` transitioning `0x00→0xFF` coupling onto an undriven high-Z `MISO` wire. Check: (1) `CSN` (`GPIO 5`) reaching Pin 4, (2) `MISO` (`GPIO 19`) wire continuity, (3) 3.3V right at NRF24 pins, (4) dead/DOA NRF24 chip (common ~15–20% DOA rate on cheap PA+LNA clones). |
| **Solid `0xFF, 0xFF, 0xFF`** | **`MISO` Driven Constant HIGH (3.3V)** | **#1 cause:** `GPIO 19 (MISO)` plugged into **`IRQ` (Pin 8)** right beside `MISO` (Pin 7) — `IRQ` is active-low and sits solid HIGH at 3.3V while idle! Also check for mirrored 2×4 header. |
| **Solid `0x00, 0x00, 0x00`** | **No Power or Short Low** | Missing `3.3V`/`GND`, split breadboard power rail, adapter board fed `3.3V` instead of `5V`, or dead module. |
| **`status=0x0E`, `aw=0x03`** | **Healthy NRF24 Silicon** | SPI works! If `ack=0` persists, check RF channel/pipe/rate match, PA saturation at close range, or missing SMA antenna. |

### 4 Hard Rules for NRF24L01+ PA+LNA Wiring & Code
1. **8-Pin Black Socket Adapter Board Trap:** Those adapters contain an onboard **AMS1117-3.3** regulator (~1.2V dropout). Power the adapter's `VCC` from ESP32 **`VIN` (`5V`)**, **NEVER `3.3V`** (feeding `3.3V` outputs `~2.1V` → silent/cold chip!). Conversely, bare NRF24 modules (no adapter) take **`3.3V` ONLY** + **`10 µF–100 µF` electrolytic + `0.1 µF` ceramic capacitors** right across `VCC`/`GND`.
2. **Anchor 2×4 Pinout to Pin 1 (Square Copper Pad) — Never Guess Top vs. Bottom:**
   ```text
   Row 1 (Square Pad side):  [1: GND] — [3: CE  -> GPIO 17 (TX2)] — [5: SCK  -> GPIO 18] — [7: MISO -> GPIO 19]
   Row 2 (Pin 2 side):       [2: VCC] — [4: CSN -> GPIO 5       ] — [6: MOSI -> GPIO 23] — [8: IRQ  -> Unconnected]
   ```
   *(On 30-pin ESP32 DevKit v1 boards, `GPIO 17` is silkscreened **`TX2`** — easy to miswire to `RX2`/`GPIO 16`!)*
3. **Lower SPI Clock to 4 MHz:** Default TMRh20 RF24 uses 10 MHz SPI, which flakes out over breadboard jumper wires. Always instantiate:
   ```cpp
   RF24 radio(NRF_CE_PIN, NRF_CSN_PIN, 4000000);
   SPI.begin(18, 19, 23, NRF_CSN_PIN);
   radio.begin(&SPI);
   ```
4. **Bench Testing PA+LNA Modules:** Keep antennas **≥ 1–2 meters apart** and default to `RF24_PA_LOW` on the desk (`RF24_PA_MAX` at 30 cm saturates the LNA front-end and drops ACKs). Always use `setRetries(5, 8)` (1500 µs delay) for `RF24_250KBPS` with ACK payloads.

---

## 2. Switching to Zero-Config ESP-NOW Long Range (Best Reliability Fallback)

When an NRF24 module is DOA or external RF wiring is unreliable, **ESP-NOW Long Range (`WIFI_PROTOCOL_LR`)** eliminates all external RF wiring on the Ground Station ESP32 (USB cable only — any physically wired NRF24 can stay attached untouched because SPI isn't initialized) and delivers:
- **Single atomic 110-byte full-float CRC-16 packet** (ESP-NOW allows up to 250 bytes — no 32-byte Frame A/B splitting!).
- **Real per-packet RSSI in dBm** (`-42` to `-95 dBm`) instead of NRF24's 1-bit `RPD`.
- **Zero MAC pairing:** Both ESP32s lock to the same channel (`ESPNOW_CHANNEL = 6`), add broadcast peer `FF:FF:FF:FF:FF:FF`, and filter packets by a 4-byte `magic` + CCITT `crc16`.

### ESP-NOW Glitches to Always Prevent in Firmware
1. **`ESP_ERR_ESPNOW_CHAN` on Core 3.x / ESP-IDF 5.x:** Lock the channel via:
   ```cpp
   esp_wifi_set_promiscuous(true);
   esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
   esp_wifi_set_promiscuous(false);
   ```
   Then set **`peerInfo.channel = 0;`** (use active interface channel) and `#if ESP_ARDUINO_VERSION_MAJOR >= 3` set `peerInfo.ifidx = WIFI_IF_STA;`.
2. **ESP32 Arduino Core 2.x vs. 3.0–3.2 vs. 3.3+ (ESP-IDF 5.5) Callback Signatures:**
   - Receive callback:
     ```cpp
     #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
     static void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
         int rssi = (info && info->rx_ctrl) ? info->rx_ctrl->rssi : -50;
         ...
     }
     #else
     static void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) { ... }
     #endif
     ```
   - Send callback (ESP-IDF 5.5 changed first parameter type!):
     ```cpp
     #if defined(ESP_IDF_VERSION) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
     static void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status)
     #else
     static void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
     #endif
     ```
3. **Core 0 Callback Crash Prevention:** `onDataRecv` runs in the Wi-Fi task on Core 0. **Never** call `Serial.printf()`, `Wire`, or `imu.calibrate()` inside `onDataRecv`. Copy the struct under `portENTER_CRITICAL(&mux)` / `portEXIT_CRITICAL(&mux)`, set a `volatile bool`, and handle it inside `loop()` on Core 1.
4. **Reliable Broadcast Commands:** Transmit Ground → UAV commands 3× (`10 ms` apart) with a monotonic `cmdId` and deduplicate `lastExecutedCmdId` on the UAV.

---

## 3. LiPo Power Rail & `I2C TRANSACTION FAILED / NACK` Prevention

### Root Cause of `I2C NACK` on Battery
- Standard ESP32 DevKit `VIN` (`5V`) feeds an **AMS1117-3.3** linear regulator with **~1.2V dropout**.
- Feeding a healthy 1S LiPo (`3.9V`) into `VIN` only outputs `3.9V − 1.2V ≈ 2.7V` on `3V3` — dropping to `~2.4V` during 350 mA Wi-Fi/ESP-NOW TX bursts, starving I2C sensors and triggering **`I2C TRANSACTION FAILED, NACK`** errors!

### Hard Power Safety Rules
1. **NEVER wire a charged 1S LiPo (`3.7V–4.2V`) directly to `3V3`:** Exceeds bare MPU6050 abs-max (`3.46V`) and ESP32/BMP280/GY-271 abs-max (`3.6V`).
2. **NEVER intentionally drain a LiPo to `3.3V` to connect to `3V3`:** At 3.3V resting, a LiPo has `<3%` capacity left and will sag below 3.0V under ESP32 TX bursts, causing brownouts and permanent cell damage/puffing.
3. **NEVER connect USB and a direct `3V3` battery simultaneously** (back-feeds the regulator).
4. **Proper Power Options:**
   - **1S LiPo:** 5V boost converter (`MT3608`) → `VIN`, **or** 3.3V buck-boost / ultra-LDO (`AP2112K-3.3`) → `3V3`.
   - **2S/3S UAV LiPo:** 5V UBEC / buck converter → `VIN`.
   - **Emergency Bench Fallback (`3.8V–4.05V` 1S LiPo only):** 1× silicon diode (`1N4007`, `~0.7V` drop → `3.1V–3.35V`) in series to `3V3` + `100 µF–470 µF` decoupling cap, with USB unplugged.
5. **Marginal-Power Firmware Survival Settings:** Lower TX power to `LOW`/`MIN` (`8–14 dBm`), lower telemetry rate to `5 Hz`, and lower `I2C_CLOCK_HZ` from `400000` to `100000` (100 kHz) to dramatically cut TX voltage sag and I2C NACKs.
