/*
 * ============================================================================
 *  CUBESAT v2 AIRBORNE TELEMETRY TRANSMITTER
 *  Sensors : BMP280 (Kalman-filtered Barometer/Altimeter)
 *            DHT11  (Non-blocking Ambient Temp & Humidity)
 *            MPU6050 (100 Hz 3D Auto-Zero + Persistent Nose Alignment + Vib)
 *            (No magnetometer!)
 *  Radio   : ESP-NOW Long Range locked to 250 kbps PHY (+20 dBm, WIFI_PS_NONE)
 *            + 3-Sample Sliding-Window Forward-Error-Recovery (FEC)
 *            -> Up to 2 consecutive dropped RF packets healed with ZERO loss!
 *
 *  Required Arduino Libraries:
 *    1. Adafruit BMP280 Library  (by Adafruit)
 *    2. DHT sensor library       (by Adafruit)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <Preferences.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>

#include "config.h"
#include "cubesat_protocol.h"
#include "kalman_baro.h"
#include "mpu6050_driver.h"

Adafruit_BMP280 bmp;
DHT dht(DHT_PIN, DHT_TYPE);
Mpu6050Driver imu;
KalmanBaro baroKf;
Preferences imuPrefs;

static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

// --- Radio & FEC Sliding Window State ---------------------------------------
bool espNowOk = false;
bool bmpOk = false;
bool dhtOk = false;
uint8_t bmpAddr = 0;

uint8_t currentTxPowerLvl = DEFAULT_TX_POWER_LVL;
int telemetryRateHz = DEFAULT_TELEMETRY_HZ;
uint32_t sampleSeq = 0;
uint16_t lastExecutedCmdId = 0;
volatile uint32_t txSentCount = 0;
volatile uint32_t txFailCount = 0;

// 3-sample sliding history ring buffer for zero-loss FEC transmissions
CubeSatSample fecWindow[CSAT_FEC_DEPTH];
uint8_t fecCount = 0;

// Thread-safe Core 0 -> Core 1 command handoff
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool hasPendingCmd = false;
CubeSatCommandPacket pendingCmd;

// --- Sensor State -----------------------------------------------------------
float seaLevelHpa = DEFAULT_SEA_LEVEL_HPA;
float bmpTempC = 0.0f;
float pressureHpa = 1013.25f;
float baseAltM = 0.0f;
float rawAltM = 0.0f;

float dhtTempC = 0.0f;
float dhtHumidity = 0.0f;
unsigned long lastDhtGoodMs = 0;

unsigned long lastImuMs = 0;
unsigned long lastBmpMs = 0;
unsigned long lastDhtMs = 0;
unsigned long lastTxMs = 0;
unsigned long lastRecoveryMs = 0;
unsigned long lastStatPrintMs = 0;
unsigned long lastLedMs = 0;
bool ledState = false;

// --- Helpers ----------------------------------------------------------------
static float safeFloat(float v) {
    return (isnan(v) || isinf(v)) ? 0.0f : v;
}

static int16_t clampI16(float v) {
    if (isnan(v) || isinf(v)) return 0;
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lroundf(v);
}

static uint16_t clampU16(float v) {
    if (isnan(v) || isinf(v) || v <= 0.0f) return 0;
    if (v > 65535.0f) return 65535;
    return (uint16_t)lroundf(v);
}

static uint8_t buildSensorMask() {
    uint8_t m = 0;
    if (bmpOk)           m |= HEALTH_BMP280_BIT;
    if (dhtOk)           m |= HEALTH_DHT11_BIT;
    if (imu.isHealthy()) m |= HEALTH_MPU6050_BIT;
    return m;
}

static void saveYawOffsetToFlash(float deg) {
    if (imuPrefs.begin("csat_imu", false)) {
        imuPrefs.putFloat("yaw_off", deg);
        imuPrefs.end();
    }
}

static float loadYawOffsetFromFlash() {
    float deg = IMU_DEFAULT_YAW_OFFSET_DEG;
    if (imuPrefs.begin("csat_imu", true)) {
        if (imuPrefs.isKey("yaw_off")) {
            deg = imuPrefs.getFloat("yaw_off", IMU_DEFAULT_YAW_OFFSET_DEG);
        }
        imuPrefs.end();
    }
    return deg;
}

// --- ESP-NOW Callbacks (Core 2.x, 3.0-3.2, and 3.3+/IDF 5.5 safe!) ----------
static void handleTxStatus(esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) txSentCount++;
    else txFailCount++;
}

#if defined(ESP_IDF_VERSION) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
    handleTxStatus(status);
}
#else
static void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void)mac_addr;
    handleTxStatus(status);
}
#endif

static void handleIncomingBytes(const uint8_t *data, int len) {
    if (!data || len != (int)sizeof(CubeSatCommandPacket)) return;

    CubeSatCommandPacket cmd;
    memcpy(&cmd, data, sizeof(cmd));
    if (cmd.magic != CSAT_MAGIC || cmd.pktType != CSAT_PKT_COMMAND) return;
    if (cmd.crc16 != csatCrc16((const uint8_t *)&cmd, sizeof(cmd) - sizeof(cmd.crc16))) return;

    portENTER_CRITICAL(&cmdMux);
    memcpy(&pendingCmd, &cmd, sizeof(cmd));
    hasPendingCmd = true;
    portEXIT_CRITICAL(&cmdMux);
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    (void)info;
    handleIncomingBytes(data, len);
}
#else
static void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
    (void)mac;
    handleIncomingBytes(data, len);
}
#endif

// --- ESP-NOW LR 250 kbps Initialization (Maximum Range, Zero Modem Sleep) ---
static bool initEspNow() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    delay(50);

    // Disable Wi-Fi modem sleep so RF packets are never dropped during sleep intervals
    esp_wifi_set_ps(WIFI_PS_NONE);

#if ESPNOW_LONG_RANGE_250K
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
#else
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
#endif

    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_max_tx_power(csatPowerToQuarterDbm(currentTxPowerLvl));

#if ESPNOW_LONG_RANGE_250K && (!defined(ESP_IDF_VERSION) || ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 1, 4))
    esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_LORA_250K);
#endif

    if (esp_now_init() != ESP_OK) {
        espNowOk = false;
        return false;
    }

    esp_now_register_send_cb(onDataSent);
    esp_now_register_recv_cb(onDataRecv);

    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, BROADCAST_MAC, 6);
    peerInfo.channel = 0; // Use active locked interface channel
    peerInfo.encrypt = false;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    peerInfo.ifidx = WIFI_IF_STA;
#endif

    if (esp_now_is_peer_exist(BROADCAST_MAC)) {
        esp_now_del_peer(BROADCAST_MAC);
    }
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        espNowOk = false;
        return false;
    }

#if ESPNOW_LONG_RANGE_250K && defined(ESP_IDF_VERSION) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 4)
    esp_now_rate_config_t rateCfg;
    memset(&rateCfg, 0, sizeof(rateCfg));
    rateCfg.phymode = WIFI_PHY_MODE_LR;
    rateCfg.rate    = WIFI_PHY_RATE_LORA_250K;
    rateCfg.ersu    = false;
    rateCfg.dcm     = false;
    esp_now_set_peer_rate_config(BROADCAST_MAC, &rateCfg);
#endif

    espNowOk = true;
    return true;
}

// --- BMP280 + Kalman Filter & DHT11 -----------------------------------------
static bool initBmp280() {
    bmpOk = false;
    if (bmp.begin(0x76)) {
        bmpAddr = 0x76;
        bmpOk = true;
    } else if (bmp.begin(0x77)) {
        bmpAddr = 0x77;
        bmpOk = true;
    }
    if (!bmpOk) return false;

    bmp.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,
        Adafruit_BMP280::SAMPLING_X16,
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_63
    );

    delay(100);
    float sum = 0.0f;
    int valid = 0;
    for (int i = 0; i < 12; i++) {
        float a = bmp.readAltitude(seaLevelHpa);
        if (!isnan(a) && !isinf(a)) {
            sum += a;
            valid++;
        }
        delay(20);
    }
    if (valid > 0) {
        baseAltM = sum / valid;
        rawAltM = baseAltM;
        baroKf.reset(0.0f);
    }
    return true;
}

static void sampleBmp280(unsigned long nowMs) {
    if (!bmpOk || (nowMs - lastBmpMs < BMP_READ_INTERVAL_MS)) return;
    float dt = (lastBmpMs == 0) ? 0.04f : (nowMs - lastBmpMs) * 0.001f;
    lastBmpMs = nowMs;

    float t = bmp.readTemperature();
    float pHpa = bmp.readPressure() / 100.0f;
    if (isnan(t) || isnan(pHpa) || pHpa < 300.0f || pHpa > 1200.0f) {
        bmpOk = false;
        return;
    }

    bmpTempC = t;
    pressureHpa = pHpa;
    rawAltM = 44330.0f * (1.0f - powf(pressureHpa / seaLevelHpa, 0.1903f));
    baroKf.update(rawAltM - baseAltM, dt);
}

static void sampleDht11(unsigned long nowMs) {
    if (nowMs - lastDhtMs < DHT_READ_INTERVAL_MS) return;
    lastDhtMs = nowMs;

    float h = dht.readHumidity();
    float t = dht.readTemperature();
    if (!isnan(h) && !isnan(t) && h >= 0.0f && h <= 100.0f) {
        dhtHumidity = h;
        dhtTempC = t;
        dhtOk = true;
        lastDhtGoodMs = nowMs;
    } else if (nowMs - lastDhtGoodMs > DHT_STALE_TIMEOUT_MS) {
        dhtOk = false;
    }
}

static void attemptRecovery(unsigned long nowMs) {
    if (nowMs - lastRecoveryMs < 4000) return;
    lastRecoveryMs = nowMs;

    if (!bmpOk && initBmp280()) {
        Serial.printf("[REC]  BMP280 restored at 0x%02X\n", bmpAddr);
    }
    if (!imu.isHealthy() && imu.begin(Wire)) {
        Serial.printf("[REC]  MPU6050 restored at 0x%02X\n", imu.address());
        if (!imu.isCalibrated()) imu.calibrate(IMU_CALIB_SAMPLES);
    }
}

// --- Command Execution ------------------------------------------------------
static void processPendingCommand() {
    if (!hasPendingCmd) return;

    CubeSatCommandPacket cmd;
    portENTER_CRITICAL(&cmdMux);
    memcpy(&cmd, &pendingCmd, sizeof(cmd));
    hasPendingCmd = false;
    portEXIT_CRITICAL(&cmdMux);

    if (cmd.cmdId != 0 && cmd.cmdId == lastExecutedCmdId) return;
    lastExecutedCmdId = cmd.cmdId;

    switch (cmd.opcode) {
        case CMD_TARE_ALT:
            if (bmpOk) {
                baseAltM = rawAltM;
                baroKf.reset(0.0f);
            }
            Serial.printf("[CMD]  TARE -> baseAlt=%.2f m\n", baseAltM);
            break;

        case CMD_CALIB_IMU:
            if (imu.calibrate(IMU_CALIB_SAMPLES)) {
                Serial.printf("[CMD]  CALIB IMU OK (raw g=[%.2f,%.2f,%.2f])\n",
                              imu.calRawGx, imu.calRawGy, imu.calRawGz);
            }
            break;

        case CMD_ALIGN_NOSE:
            if (imu.alignNoseFromPitchUp()) {
                saveYawOffsetToFlash(imu.yawOffsetDeg());
                Serial.printf("[CMD]  SET NOSE OK -> yawMount=%.1f deg (saved)\n", imu.yawOffsetDeg());
            } else {
                Serial.println(F("[CMD]  SET NOSE FAILED: pitch nose UP ~25-35 deg first."));
            }
            break;

        case CMD_SET_YAW_OFF: {
            float deg = (cmd.param == 9999) ? imu.rotateYaw90() : (cmd.param / 10.0f);
            if (cmd.param != 9999) imu.setYawOffsetDeg(deg);
            saveYawOffsetToFlash(imu.yawOffsetDeg());
            Serial.printf("[CMD]  YAW MOUNT -> %.1f deg (saved)\n", imu.yawOffsetDeg());
            break;
        }

        case CMD_SET_RATE: {
            int r = (int)cmd.param;
            if (r < MIN_TELEMETRY_HZ) r = MIN_TELEMETRY_HZ;
            if (r > MAX_TELEMETRY_HZ) r = MAX_TELEMETRY_HZ;
            telemetryRateHz = r;
            Serial.printf("[CMD]  RATE -> %d Hz\n", telemetryRateHz);
            break;
        }

        case CMD_SET_QNH: {
            float q = cmd.param / 100.0f;
            if (q >= 850.0f && q <= 1100.0f) {
                seaLevelHpa = q;
                if (bmpOk) {
                    rawAltM = 44330.0f * (1.0f - powf(pressureHpa / seaLevelHpa, 0.1903f));
                    baroKf.reset(rawAltM - baseAltM);
                }
                Serial.printf("[CMD]  QNH -> %.2f hPa\n", seaLevelHpa);
            }
            break;
        }

        case CMD_SET_TX_POWER: {
            int p = (int)cmd.param;
            if (p >= 0 && p <= 3) {
                currentTxPowerLvl = (uint8_t)p;
                esp_wifi_set_max_tx_power(csatPowerToQuarterDbm(currentTxPowerLvl));
                Serial.printf("[CMD]  TX POWER -> lvl %u (%.1f dBm)\n",
                              currentTxPowerLvl, csatPowerToQuarterDbm(currentTxPowerLvl) / 4.0f);
            }
            break;
        }

        default:
            break;
    }
}

// --- Build Sample & Push into 3x Sliding-Window FEC Frame -------------------
static void transmitFecTelemetry(unsigned long nowMs) {
    if (!espNowOk) return;

    sampleSeq++;

    CubeSatSample s;
    s.seq         = sampleSeq;
    s.uptimeMs    = (uint32_t)nowMs;
    s.sensorMask  = buildSensorMask();
    s.flags       = 0;
    s.pressurePa  = (int32_t)lroundf(safeFloat(pressureHpa) * 100.0f);
    s.altAslCm    = (int32_t)lroundf(safeFloat(baseAltM + baroKf.altM) * 100.0f);
    s.altAglCm    = (int32_t)lroundf(safeFloat(baroKf.altM) * 100.0f);
    s.vspeedCms   = clampI16(safeFloat(baroKf.vspeedMs) * 100.0f);
    s.bmpTempC100 = clampI16(safeFloat(bmpTempC) * 100.0f);
    s.dhtTempC10  = clampI16(safeFloat(dhtTempC) * 10.0f);
    s.dhtHumP10   = clampU16(safeFloat(dhtHumidity) * 10.0f);
    s.axMg        = clampI16(safeFloat(imu.ax) * 1000.0f);
    s.ayMg        = clampI16(safeFloat(imu.ay) * 1000.0f);
    s.azMg        = clampI16(safeFloat(imu.az) * 1000.0f);
    s.gx50        = clampI16(safeFloat(imu.gx) * 50.0f);
    s.gy50        = clampI16(safeFloat(imu.gy) * 50.0f);
    s.gz50        = clampI16(safeFloat(imu.gz) * 50.0f);
    s.rollCdeg    = clampI16(safeFloat(imu.roll) * 100.0f);
    s.pitchCdeg   = clampI16(safeFloat(imu.pitch) * 100.0f);
    s.yawCdeg     = clampI16(safeFloat(imu.yaw) * 100.0f);
    s.totalGMg    = clampU16(safeFloat(imu.totalG) * 1000.0f);
    s.vibRmsMg    = clampU16(safeFloat(imu.vibRmsG) * 1000.0f);
    s.imuTempC100 = clampI16(safeFloat(imu.tempC) * 100.0f);

    // Shift sliding FEC history window [oldest -> newest]
    if (fecCount < CSAT_FEC_DEPTH) {
        fecWindow[fecCount++] = s;
    } else {
        fecWindow[0] = fecWindow[1];
        fecWindow[1] = fecWindow[2];
        fecWindow[2] = s;
    }

    CubeSatFecPacket pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic       = CSAT_MAGIC;
    pkt.pktType     = CSAT_PKT_TELEMETRY_FEC;
    pkt.sampleCount = fecCount;
    pkt.rateHz      = (uint8_t)telemetryRateHz;
    pkt.txPowerLvl  = currentTxPowerLvl;
    for (uint8_t i = 0; i < fecCount; i++) {
        pkt.samples[i] = fecWindow[i];
    }
    pkt.crc16 = csatCrc16((const uint8_t *)&pkt, sizeof(pkt) - sizeof(pkt.crc16));

    esp_now_send(BROADCAST_MAC, (const uint8_t *)&pkt, sizeof(pkt));
}

static void updateLed(unsigned long nowMs) {
    bool allOk = (buildSensorMask() == 0x07) && espNowOk;
    unsigned long interval = allOk ? 500 : 140;
    if (nowMs - lastLedMs >= interval) {
        lastLedMs = nowMs;
        ledState = !ledState;
        digitalWrite(STATUS_LED_PIN, ledState ? HIGH : LOW);
    }
}

void setup() {
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, HIGH);

    Serial.begin(SERIAL_BAUD);
    delay(400);
    Serial.println();
    Serial.println(F("==============================================================="));
    Serial.println(F("  CUBESAT v2 TRANSMITTER (ESP-NOW LR-250K + 3x FEC + KALMAN)"));
    Serial.println(F("==============================================================="));

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(I2C_CLOCK_HZ);
    Serial.printf("[I2C]  SDA=GPIO%d, SCL=GPIO%d @ %d Hz\n", I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);

    if (initBmp280()) {
        Serial.printf("[BMP]  BMP280 OK at 0x%02X (Kalman active, baseAlt=%.2f m)\n", bmpAddr, baseAltM);
    } else {
        Serial.println(F("[BMP]  WARNING: BMP280 not found at 0x76/0x77! Will retry."));
    }

    dht.begin();
    Serial.printf("[DHT]  DHT11 on GPIO%d (non-blocking %d ms poll)\n", DHT_PIN, DHT_READ_INTERVAL_MS);

    if (imu.begin(Wire)) {
        imu.setYawOffsetDeg(loadYawOffsetFromFlash());
        Serial.printf("[IMU]  MPU6050 OK at 0x%02X (yawMount=%.1f deg) - locking 3D zero pose...\n",
                      imu.address(), imu.yawOffsetDeg());
        if (imu.calibrate(IMU_CALIB_SAMPLES)) {
            Serial.printf("[IMU]  Auto-zero complete! raw g=[%.2f,%.2f,%.2f] -> [0,0,+1g]\n",
                          imu.calRawGx, imu.calRawGy, imu.calRawGz);
        }
    } else {
        Serial.println(F("[IMU]  WARNING: MPU6050 not found at 0x68/0x69! Will retry."));
    }

    if (initEspNow()) {
        Serial.printf("[RF]   ESP-NOW OK | Mode=%s | Ch=%d | Pwr=%.1f dBm | FEC=3x (%u B/pkt) | MAC=%s\n",
                      ESPNOW_LONG_RANGE_250K ? "LR-250K" : "STD",
                      ESPNOW_CHANNEL,
                      csatPowerToQuarterDbm(currentTxPowerLvl) / 4.0f,
                      (unsigned int)sizeof(CubeSatFecPacket),
                      WiFi.macAddress().c_str());
    } else {
        Serial.println(F("[RF]   ERROR: ESP-NOW init failed!"));
    }

    digitalWrite(STATUS_LED_PIN, LOW);
}

void loop() {
    unsigned long nowMs = millis();

    processPendingCommand();

    // 1. 100 Hz IMU attitude + vibration fusion
    if (nowMs - lastImuMs >= IMU_LOOP_INTERVAL_MS) {
        lastImuMs = nowMs;
        imu.update(COMP_FILTER_ALPHA);
    }

    // 2. 25 Hz Kalman barometer & 0.5 Hz non-blocking DHT11
    sampleBmp280(nowMs);
    sampleDht11(nowMs);

    // 3. Transmit 3-sample FEC sliding-window packet
    unsigned long txInterval = (unsigned long)(1000 / telemetryRateHz);
    if (nowMs - lastTxMs >= txInterval) {
        lastTxMs = nowMs;
        transmitFecTelemetry(nowMs);
    }

    attemptRecovery(nowMs);
    updateLed(nowMs);

    if (nowMs - lastStatPrintMs >= 3000) {
        lastStatPrintMs = nowMs;
        Serial.printf("[TX]   seq=%lu sent=%lu fail=%lu @ %dHz | AGL=%.2fm VS=%+.2fm/s P=%.2fhPa | "
                      "T=%.1fC H=%.0f%% | R=%+.1f P=%+.1f G=%.2f Vib=%.3fg | ok=0x%X\n",
                      (unsigned long)sampleSeq, (unsigned long)txSentCount, (unsigned long)txFailCount,
                      telemetryRateHz, baroKf.altM, baroKf.vspeedMs, pressureHpa,
                      dhtTempC, dhtHumidity, imu.roll, imu.pitch, imu.totalG, imu.vibRmsG,
                      buildSensorMask());
    }
}
