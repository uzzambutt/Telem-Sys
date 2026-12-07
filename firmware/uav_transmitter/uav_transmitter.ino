/*
 * ============================================================================
 *  ESP32 UAV TELEMETRY TRANSMITTER (AIRBORNE NODE - ESP-NOW LONG RANGE)
 *  Sensors : BMP280  (I2C Barometer / Altimeter)
 *            DHT11   (Digital Ambient Temp & Humidity)
 *            MPU6050 (I2C 6-Axis IMU: Accelerometer + Gyroscope)
 *            GY-271  (I2C Magnetometer: Auto-detects QMC5883L or HMC5883L)
 *  Radio   : Built-in ESP32 ESP-NOW Long Range (2.4 GHz, 20 dBm, zero pairing)
 *
 *  Required Arduino Libraries (install via Arduino Library Manager):
 *    1. Adafruit BMP280 Library  (by Adafruit)
 *    2. DHT sensor library       (by Adafruit)
 *    (ESP-NOW, MPU6050, and GY-271 are built in — no extra libraries needed!)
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
#include "espnow_protocol.h"
#include "mpu6050_driver.h"
#include "gy271_driver.h"

// --- Hardware Instances -----------------------------------------------------
Adafruit_BMP280 bmp;
DHT dht(DHT_PIN, DHT_TYPE);
Mpu6050Driver imu;
Gy271Driver mag;
Preferences imuPrefs;

static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

// --- Radio & Telemetry State ------------------------------------------------
bool espNowOk = false;
bool bmpOk = false;
bool dhtOk = false;
uint8_t bmpAddr = 0;

uint8_t currentTxPowerLvl = DEFAULT_TX_POWER_LVL;
int telemetryRateHz = DEFAULT_TELEMETRY_HZ;
uint32_t packetSeq = 0;
uint16_t lastExecutedCmdId = 0;
volatile uint32_t txOkCount = 0;
volatile uint32_t txFailCount = 0;

// Thread-safe incoming command handoff (Core 0 Wi-Fi callback -> Core 1 loop)
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool hasPendingCmd = false;
EspNowCommandPacket pendingCmd;

float seaLevelHpa = DEFAULT_SEA_LEVEL_HPA;
float bmpTempC = 0.0f;
float pressureHpa = 1013.25f;
float rawAltM = 0.0f;
float baseAltM = 0.0f;
float relAltM = 0.0f;
float prevRelAltM = 0.0f;
float vspeedMs = 0.0f;

float dhtTempC = 0.0f;
float dhtHumidity = 0.0f;
unsigned long lastDhtGoodMs = 0;

unsigned long lastImuMs = 0;
unsigned long lastMagMs = 0;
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

static uint8_t buildSensorMask() {
    uint8_t m = 0;
    if (bmpOk)               m |= HEALTH_BMP280_BIT;
    if (dhtOk)               m |= HEALTH_DHT11_BIT;
    if (imu.isHealthy())     m |= HEALTH_MPU6050_BIT;
    if (mag.isHealthy())     m |= HEALTH_GY271_BIT;
    if (mag.isQmc5883l())    m |= HEALTH_GY271_IS_QMC;
    if (mag.isCalibrating()) m |= HEALTH_MAGCAL_ACTIVE;
    return m;
}

// --- ESP-NOW Callbacks (Compatible with ESP32 Arduino Core 2.x & 3.x) -------
static void handleTxStatus(esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) {
        txOkCount++;
    } else {
        txFailCount++;
    }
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
    if (!data || len != (int)sizeof(EspNowCommandPacket)) return;

    EspNowCommandPacket cmd;
    memcpy(&cmd, data, sizeof(cmd));
    if (cmd.magic != ESPNOW_MAGIC || cmd.pktType != PKT_TYPE_COMMAND) return;

    uint16_t expectedCrc = calcCrc16((const uint8_t *)&cmd, sizeof(cmd) - sizeof(cmd.crc16));
    if (cmd.crc16 != expectedCrc) return;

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

// --- ESP-NOW Initialization -------------------------------------------------
static bool initEspNow() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    delay(50);

#if ESPNOW_LONG_RANGE_MODE
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
#else
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
#endif
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_max_tx_power(txPowerLevelToQuarterDbm(currentTxPowerLvl));

    if (esp_now_init() != ESP_OK) {
        espNowOk = false;
        return false;
    }

    esp_now_register_send_cb(onDataSent);
    esp_now_register_recv_cb(onDataRecv);

    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, BROADCAST_MAC, 6);
    peerInfo.channel = 0; // Use active locked interface channel (ESPNOW_CHANNEL)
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

    espNowOk = true;
    return true;
}

// --- Sensor Initialization & Sampling ---------------------------------------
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
    for (int i = 0; i < 10; i++) {
        float a = bmp.readAltitude(seaLevelHpa);
        if (!isnan(a) && !isinf(a)) {
            sum += a;
            valid++;
        }
        delay(25);
    }
    if (valid > 0) {
        baseAltM = sum / valid;
        rawAltM = baseAltM;
        relAltM = 0.0f;
        prevRelAltM = 0.0f;
        vspeedMs = 0.0f;
    }
    return true;
}

static void sampleBmp280(unsigned long nowMs) {
    if (!bmpOk || (nowMs - lastBmpMs < BMP_READ_INTERVAL_MS)) return;
    float dt = (lastBmpMs == 0) ? 0.05f : (nowMs - lastBmpMs) * 0.001f;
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
    relAltM = rawAltM - baseAltM;

    if (dt > 0.01f && dt < 2.0f) {
        vspeedMs = 0.80f * vspeedMs + 0.20f * ((relAltM - prevRelAltM) / dt);
    }
    prevRelAltM = relAltM;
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
        if (!imu.isCalibrated()) {
            imu.calibrate(IMU_CALIB_SAMPLES);
        }
    }
    if (!mag.isHealthy() && mag.begin(Wire)) {
        Serial.printf("[REC]  GY-271 (%s) restored at 0x%02X\n", mag.chipName(), mag.address());
    }
}

static void saveYawOffsetToFlash(float deg) {
    if (imuPrefs.begin("uav_imu", false)) {
        imuPrefs.putFloat("yaw_off", deg);
        imuPrefs.end();
    }
}

static float loadYawOffsetFromFlash() {
    float deg = IMU_DEFAULT_YAW_OFFSET_DEG;
    if (imuPrefs.begin("uav_imu", true)) {
        if (imuPrefs.isKey("yaw_off")) {
            deg = imuPrefs.getFloat("yaw_off", IMU_DEFAULT_YAW_OFFSET_DEG);
        }
        imuPrefs.end();
    }
    return deg;
}

// --- Execute Ground -> UAV Command Received via ESP-NOW ---------------------
static void processPendingCommand() {
    if (!hasPendingCmd) return;

    EspNowCommandPacket cmd;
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
                relAltM = 0.0f;
                prevRelAltM = 0.0f;
                vspeedMs = 0.0f;
            }
            Serial.printf("[CMD]  TARE -> baseAlt=%.2f m\n", baseAltM);
            break;

        case CMD_CALIB_IMU:
            Serial.println(F("[CMD]  CALIB IMU started (setting current 3D pose as zero)..."));
            if (imu.calibrate(IMU_CALIB_SAMPLES)) {
                Serial.printf("[CMD]  CALIB IMU done (raw g=[%.2f, %.2f, %.2f] -> zeroed [0, 0, +1g]).\n",
                              imu.calRawGx, imu.calRawGy, imu.calRawGz);
            }
            break;

        case CMD_CALIB_MAG:
            mag.startCalibration(MAG_CALIB_DURATION_MS);
            Serial.printf("[CMD]  MAGCAL started (%d s figure-8 rotation)\n",
                          MAG_CALIB_DURATION_MS / 1000);
            break;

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
                    relAltM = rawAltM - baseAltM;
                }
                Serial.printf("[CMD]  QNH -> %.2f hPa\n", seaLevelHpa);
            }
            break;
        }

        case CMD_SET_TX_POWER: {
            int p = (int)cmd.param;
            if (p >= 0 && p <= 3) {
                currentTxPowerLvl = (uint8_t)p;
                esp_wifi_set_max_tx_power(txPowerLevelToQuarterDbm(currentTxPowerLvl));
                Serial.printf("[CMD]  TX Power -> level %u (%.1f dBm)\n",
                              currentTxPowerLvl, txPowerLevelToQuarterDbm(currentTxPowerLvl) / 4.0f);
            }
            break;
        }

        case CMD_ALIGN_NOSE:
            if (imu.alignNoseFromPitchUp()) {
                saveYawOffsetToFlash(imu.yawOffsetDeg());
                Serial.printf("[CMD]  ALIGN_NOSE OK -> saved yaw mounting offset = %.1f deg\n",
                              imu.yawOffsetDeg());
            } else {
                Serial.println(F("[CMD]  ALIGN_NOSE FAILED: tilt the UAV nose UP ~25-35 deg and try again!"));
            }
            break;

        case CMD_SET_YAW_OFF: {
            float newOff = (cmd.param == 9999) ? imu.rotateYaw90() : (cmd.param / 10.0f);
            if (cmd.param != 9999) {
                imu.setYawOffsetDeg(newOff);
            }
            saveYawOffsetToFlash(imu.yawOffsetDeg());
            Serial.printf("[CMD]  YAW MOUNT OFFSET -> %.1f deg (saved to flash)\n",
                          imu.yawOffsetDeg());
            break;
        }

        default:
            break;
    }
}

// --- Transmit Single Atomic 110-Byte ESP-NOW Telemetry Packet ---------------
static void transmitTelemetry(unsigned long nowMs) {
    if (!espNowOk) return;

    packetSeq++;

    EspNowTelemetryPacket pkt;
    pkt.magic       = ESPNOW_MAGIC;
    pkt.pktType     = PKT_TYPE_TELEMETRY;
    pkt.sensorMask  = buildSensorMask();
    pkt.rateHz      = (uint8_t)telemetryRateHz;
    pkt.txPowerLvl  = currentTxPowerLvl;
    pkt.seq         = packetSeq;
    pkt.uptimeMs    = (uint32_t)nowMs;

    pkt.bmpTempC    = safeFloat(bmpTempC);
    pkt.pressureHpa = safeFloat(pressureHpa);
    pkt.altAslM     = safeFloat(rawAltM);
    pkt.altAglM     = safeFloat(relAltM);
    pkt.vspeedMs    = safeFloat(vspeedMs);

    pkt.dhtTempC    = safeFloat(dhtTempC);
    pkt.dhtHumidity = safeFloat(dhtHumidity);

    pkt.ax          = safeFloat(imu.ax);
    pkt.ay          = safeFloat(imu.ay);
    pkt.az          = safeFloat(imu.az);
    pkt.gx          = safeFloat(imu.gx);
    pkt.gy          = safeFloat(imu.gy);
    pkt.gz          = safeFloat(imu.gz);
    pkt.roll        = safeFloat(imu.roll);
    pkt.pitch       = safeFloat(imu.pitch);
    pkt.yaw         = safeFloat(imu.yaw);
    pkt.totalG      = safeFloat(imu.totalG);
    pkt.imuTempC    = safeFloat(imu.tempC);

    pkt.mx          = safeFloat(mag.mx);
    pkt.my          = safeFloat(mag.my);
    pkt.mz          = safeFloat(mag.mz);
    pkt.magFieldUt  = safeFloat(mag.fieldUt);
    pkt.headingDeg  = safeFloat(mag.headingDeg);

    pkt.crc16       = calcCrc16((const uint8_t *)&pkt, sizeof(pkt) - sizeof(pkt.crc16));

    esp_now_send(BROADCAST_MAC, (const uint8_t *)&pkt, sizeof(pkt));
}

static void updateLed(unsigned long nowMs) {
    bool allOk = ((buildSensorMask() & 0x0F) == 0x0F) && espNowOk;
    unsigned long interval = allOk ? 500 : 140;
    if (nowMs - lastLedMs >= interval) {
        lastLedMs = nowMs;
        ledState = !ledState;
        digitalWrite(STATUS_LED_PIN, ledState ? HIGH : LOW);
    }
}

// --- Arduino Setup & Loop ---------------------------------------------------
void setup() {
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, HIGH);

    Serial.begin(SERIAL_BAUD);
    delay(400);
    Serial.println();
    Serial.println(F("=========================================================="));
    Serial.println(F("  ESP32 UAV TRANSMITTER (ESP-NOW LONG RANGE + GY-271)"));
    Serial.println(F("=========================================================="));

    // Shared I2C bus: BMP280 + MPU6050 + GY-271
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(I2C_CLOCK_HZ);
    Serial.printf("[I2C]  SDA=GPIO%d, SCL=GPIO%d @ %d Hz\n",
                  I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);

    // 1. BMP280
    if (initBmp280()) {
        Serial.printf("[BMP]  BMP280 OK at 0x%02X (baseAlt=%.2f m)\n", bmpAddr, baseAltM);
    } else {
        Serial.println(F("[BMP]  WARNING: BMP280 not found at 0x76/0x77! Will retry."));
    }

    // 2. DHT11
    dht.begin();
    Serial.printf("[DHT]  DHT11 on GPIO%d (poll every %d ms)\n", DHT_PIN, DHT_READ_INTERVAL_MS);

    // 3. MPU6050 (3D auto-zeroing + saved horizontal nose/side mounting offset!)
    if (imu.begin(Wire)) {
        float savedYawOff = loadYawOffsetFromFlash();
        imu.setYawOffsetDeg(savedYawOff);
        Serial.printf("[IMU]  MPU6050 OK at 0x%02X (yawMount=%.1f deg) - locking current 3D pose as zero...\n",
                      imu.address(), imu.yawOffsetDeg());
        if (imu.calibrate(IMU_CALIB_SAMPLES)) {
            Serial.printf("[IMU]  Auto-zero complete! Raw g=[%.2f, %.2f, %.2f] -> Body [0.00, 0.00, +1.00g], R=0 P=0 Y=0\n",
                          imu.calRawGx, imu.calRawGy, imu.calRawGz);
        }
    } else {
        Serial.println(F("[IMU]  WARNING: MPU6050 not found at 0x68/0x69! Will retry."));
    }

    // 4. GY-271 Magnetometer (QMC5883L or HMC5883L)
    if (mag.begin(Wire)) {
        Serial.printf("[MAG]  GY-271 OK -> %s at 0x%02X\n", mag.chipName(), mag.address());
    } else {
        Serial.println(F("[MAG]  WARNING: GY-271 not found at 0x0D (QMC) or 0x1E (HMC)! Will retry."));
    }

    // 5. ESP-NOW Long Range
    if (initEspNow()) {
        Serial.printf("[RF]   ESP-NOW OK | Mode=%s | Ch=%d | TxPwr=%.1f dBm | MAC=%s | Pkt=%u B\n",
                      ESPNOW_LONG_RANGE_MODE ? "LR (Long Range)" : "Standard",
                      ESPNOW_CHANNEL,
                      txPowerLevelToQuarterDbm(currentTxPowerLvl) / 4.0f,
                      WiFi.macAddress().c_str(),
                      (unsigned int)sizeof(EspNowTelemetryPacket));
    } else {
        Serial.println(F("[RF]   ERROR: ESP-NOW init failed!"));
    }

    digitalWrite(STATUS_LED_PIN, LOW);
}

void loop() {
    unsigned long nowMs = millis();

    // 1. Process any command received from Ground Station
    processPendingCommand();

    // 2. High-rate IMU fusion (50 Hz)
    if (nowMs - lastImuMs >= IMU_LOOP_INTERVAL_MS) {
        lastImuMs = nowMs;
        imu.update(COMP_FILTER_ALPHA);
    }

    // 3. GY-271 tilt-compensated magnetometer (40 Hz)
    if (nowMs - lastMagMs >= MAG_READ_INTERVAL_MS) {
        lastMagMs = nowMs;
        mag.update(imu.roll, imu.pitch, MAGNETIC_DECLINATION_DEG);
    }

    // 4. Barometer & DHT11
    sampleBmp280(nowMs);
    sampleDht11(nowMs);

    // 5. Transmit ESP-NOW telemetry packet at configured rate
    unsigned long txInterval = (unsigned long)(1000 / telemetryRateHz);
    if (nowMs - lastTxMs >= txInterval) {
        lastTxMs = nowMs;
        transmitTelemetry(nowMs);
    }

    // 6. Periodic sensor recovery & status LED
    attemptRecovery(nowMs);
    updateLed(nowMs);

    // 7. Diagnostic USB summary every 3 s
    if (nowMs - lastStatPrintMs >= 3000) {
        lastStatPrintMs = nowMs;
        Serial.printf("[TX]   seq=%lu sent=%lu fail=%lu | AGL=%.2fm P=%.2fhPa | "
                      "T=%.1fC H=%.0f%% | R=%.1f P=%.1f HDG=%.1fdeg (|B|=%.1fuT) | mask=0x%02X\n",
                      (unsigned long)packetSeq, (unsigned long)txOkCount, (unsigned long)txFailCount,
                      relAltM, pressureHpa, dhtTempC, dhtHumidity,
                      imu.roll, imu.pitch, mag.headingDeg, mag.fieldUt, buildSensorMask());
    }
}
