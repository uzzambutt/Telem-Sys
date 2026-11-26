/*
 * ============================================================================
 *  ESP32 UAV TELEMETRY TRANSMITTER (AIRBORNE NODE)
 *  Sensors : BMP280  (I2C Barometer / Altimeter)
 *            DHT11   (Digital Ambient Temp & Humidity)
 *            MPU6050 (I2C 6-Axis IMU: Accelerometer + Gyroscope)
 *            GY-271  (I2C Magnetometer: Auto-detects QMC5883L or HMC5883L)
 *  Radio   : NRF24L01+ PA+LNA (VSPI, 250 kbps, Channel 108, CRC-16, ACK Cmds)
 *
 *  Required Arduino Libraries (install via Arduino Library Manager):
 *    1. RF24                     (by TMRh20)
 *    2. Adafruit BMP280 Library  (by Adafruit)
 *    3. DHT sensor library       (by Adafruit)
 *    (MPU6050 and GY-271 use built-in headers — no extra libraries needed!)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <RF24.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>

#include "config.h"
#include "rf_protocol.h"
#include "mpu6050_driver.h"
#include "gy271_driver.h"

// --- Hardware Instances -----------------------------------------------------
RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);
Adafruit_BMP280 bmp;
DHT dht(DHT_PIN, DHT_TYPE);
Mpu6050Driver imu;
Gy271Driver mag;

const uint8_t rfPipeAddr[6] = RF_PIPE_ADDRESS;

// --- Radio & Telemetry State ------------------------------------------------
bool radioOk = false;
bool bmpOk = false;
bool dhtOk = false;
uint8_t bmpAddr = 0;

uint8_t currentPaLevel = (uint8_t)RF_DEFAULT_PA_LEVEL;
int telemetryRateHz = DEFAULT_TELEMETRY_HZ;
uint16_t packetSeq = 0;
uint16_t lastExecutedCmdId = 0;
uint32_t txAckCount = 0;
uint32_t txFailCount = 0;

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

static int16_t clampInt16(float v) {
    if (isnan(v) || isinf(v)) return 0;
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lroundf(v);
}

static uint16_t clampUInt16(float v) {
    if (isnan(v) || isinf(v) || v <= 0.0f) return 0;
    if (v > 65535.0f) return 65535;
    return (uint16_t)lroundf(v);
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

// --- NRF24L01+ PA+LNA Initialization ----------------------------------------
static bool initRadio() {
    SPI.begin(18, 19, 23, NRF_CSN_PIN);
    if (!radio.begin()) {
        radioOk = false;
        return false;
    }

    radio.setChannel(RF_CHANNEL);
    radio.setDataRate(RF24_250KBPS);           // Best sensitivity (-94 dBm) for PA+LNA range
    radio.setCRCLength(RF24_CRC_16);           // 16-bit hardware CRC
    radio.setPALevel((rf24_pa_dbm_e)currentPaLevel, true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();                  // Receive Ground -> UAV commands inside ACKs
    radio.setRetries(5, 8);                    // 1500 us delay (required for 250 kbps + ACK payload)
    radio.openWritingPipe(rfPipeAddr);
    radio.stopListening();

    radioOk = radio.isChipConnected();
    return radioOk;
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
    }
    if (!mag.isHealthy() && mag.begin(Wire)) {
        Serial.printf("[REC]  GY-271 (%s) restored at 0x%02X\n", mag.chipName(), mag.address());
    }
    if (!radioOk && initRadio()) {
        Serial.println(F("[REC]  NRF24L01+ restored!"));
    }
}

// --- Execute Ground -> UAV Command Received via NRF24 ACK Payload -----------
static void handleAckCommand(const RfCommand &cmd) {
    if (cmd.magic != RF_CMD_MAGIC || cmd.opcode == CMD_NONE) return;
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
            Serial.println(F("[CMD]  CALIB IMU started..."));
            imu.calibrate(IMU_CALIB_SAMPLES);
            Serial.println(F("[CMD]  CALIB IMU done."));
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

        case CMD_SET_PA_LEVEL: {
            int p = (int)cmd.param;
            if (p >= 0 && p <= 3) {
                currentPaLevel = (uint8_t)p;
                radio.setPALevel((rf24_pa_dbm_e)currentPaLevel, true);
                Serial.printf("[CMD]  RF PA Level -> %u\n", currentPaLevel);
            }
            break;
        }

        default:
            break;
    }
}

static void checkAckPayload() {
    while (radio.isAckPayloadAvailable()) {
        uint8_t len = radio.getDynamicPayloadSize();
        if (len == sizeof(RfCommand)) {
            RfCommand cmd;
            radio.read(&cmd, sizeof(cmd));
            handleAckCommand(cmd);
        } else {
            uint8_t dump[32];
            radio.read(dump, len > 32 ? 32 : len);
        }
    }
}

// --- Transmit Paired 32-Byte RF Telemetry Frames ----------------------------
static void transmitTelemetryPair(unsigned long nowMs) {
    if (!radioOk) return;

    packetSeq++;

    RfFrameA frameA;
    frameA.frameType   = RF_FRAME_TYPE_A;
    frameA.sensorMask  = buildSensorMask();
    frameA.seq         = packetSeq;
    frameA.uptimeMs    = (uint32_t)nowMs;
    frameA.pressurePa  = (int32_t)lroundf(safeFloat(pressureHpa) * 100.0f);
    frameA.altAslCm    = (int32_t)lroundf(safeFloat(rawAltM) * 100.0f);
    frameA.altAglCm    = (int32_t)lroundf(safeFloat(relAltM) * 100.0f);
    frameA.vspeedCms   = clampInt16(safeFloat(vspeedMs) * 100.0f);
    frameA.rollCdeg    = clampInt16(safeFloat(imu.roll) * 100.0f);
    frameA.pitchCdeg   = clampInt16(safeFloat(imu.pitch) * 100.0f);
    frameA.yawCdeg     = clampInt16(safeFloat(imu.yaw) * 100.0f);
    frameA.headingCdeg = clampUInt16(safeFloat(mag.headingDeg) * 100.0f);
    frameA.rateHz      = (uint8_t)telemetryRateHz;
    frameA.txPowerLvl  = currentPaLevel;

    RfFrameB frameB;
    frameB.frameType   = RF_FRAME_TYPE_B;
    frameB.protocolVer = RF_PROTOCOL_VERSION;
    frameB.seq         = packetSeq;
    frameB.axMg        = clampInt16(safeFloat(imu.ax) * 1000.0f);
    frameB.ayMg        = clampInt16(safeFloat(imu.ay) * 1000.0f);
    frameB.azMg        = clampInt16(safeFloat(imu.az) * 1000.0f);
    frameB.gxScaled    = clampInt16(safeFloat(imu.gx) * 50.0f);
    frameB.gyScaled    = clampInt16(safeFloat(imu.gy) * 50.0f);
    frameB.gzScaled    = clampInt16(safeFloat(imu.gz) * 50.0f);
    frameB.magX_dUt    = clampInt16(safeFloat(mag.mx) * 10.0f);
    frameB.magY_dUt    = clampInt16(safeFloat(mag.my) * 10.0f);
    frameB.magZ_dUt    = clampInt16(safeFloat(mag.mz) * 10.0f);
    frameB.bmpTempC100 = clampInt16(safeFloat(bmpTempC) * 100.0f);
    frameB.dhtTempC10  = clampInt16(safeFloat(dhtTempC) * 10.0f);
    frameB.dhtHumP10   = clampUInt16(safeFloat(dhtHumidity) * 10.0f);
    frameB.imuTempC100 = clampInt16(safeFloat(imu.tempC) * 100.0f);
    frameB.totalGMg    = clampUInt16(safeFloat(imu.totalG) * 1000.0f);

    bool okA = radio.write(&frameA, sizeof(frameA));
    if (okA) checkAckPayload();

    bool okB = radio.write(&frameB, sizeof(frameB));
    if (okB) checkAckPayload();

    if (okA && okB) {
        txAckCount++;
    } else {
        txFailCount++;
        if (!radio.isChipConnected()) {
            radioOk = false;
        }
    }
}

static void updateLed(unsigned long nowMs) {
    bool allSensorsOk = ((buildSensorMask() & 0x0F) == 0x0F) && radioOk;
    unsigned long interval = allSensorsOk ? 500 : 140;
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
    Serial.println(F("======================================================"));
    Serial.println(F("  ESP32 UAV TRANSMITTER (NRF24L01+ PA+LNA + GY-271)"));
    Serial.println(F("======================================================"));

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

    // 3. MPU6050
    if (imu.begin(Wire)) {
        Serial.printf("[IMU]  MPU6050 OK at 0x%02X - calibrating (keep UAV level)...\n", imu.address());
        imu.calibrate(IMU_CALIB_SAMPLES);
        Serial.println(F("[IMU]  MPU6050 calibration complete."));
    } else {
        Serial.println(F("[IMU]  WARNING: MPU6050 not found at 0x68/0x69! Will retry."));
    }

    // 4. GY-271 Magnetometer (QMC5883L or HMC5883L)
    if (mag.begin(Wire)) {
        Serial.printf("[MAG]  GY-271 OK -> %s at 0x%02X\n", mag.chipName(), mag.address());
    } else {
        Serial.println(F("[MAG]  WARNING: GY-271 not found at 0x0D (QMC) or 0x1E (HMC)! Will retry."));
    }

    // 5. NRF24L01+ PA+LNA
    if (initRadio()) {
        Serial.printf("[RF]   NRF24L01+ PA+LNA OK | Ch=%d (2508 MHz) | 250 kbps | Pipe=%s | PA=%u\n",
                      RF_CHANNEL, RF_PIPE_ADDRESS, currentPaLevel);
    } else {
        Serial.println(F("[RF]   ERROR: NRF24L01+ not responding on VSPI! Check wiring & 3.3V cap."));
    }

    digitalWrite(STATUS_LED_PIN, LOW);
}

void loop() {
    unsigned long nowMs = millis();

    // 1. High-rate IMU fusion (50 Hz)
    if (nowMs - lastImuMs >= IMU_LOOP_INTERVAL_MS) {
        lastImuMs = nowMs;
        imu.update(COMP_FILTER_ALPHA);
    }

    // 2. GY-271 tilt-compensated magnetometer (40 Hz)
    if (nowMs - lastMagMs >= MAG_READ_INTERVAL_MS) {
        lastMagMs = nowMs;
        mag.update(imu.roll, imu.pitch, MAGNETIC_DECLINATION_DEG);
    }

    // 3. Barometer & DHT11
    sampleBmp280(nowMs);
    sampleDht11(nowMs);

    // 4. Transmit RF telemetry pair at configured rate
    unsigned long txInterval = (unsigned long)(1000 / telemetryRateHz);
    if (nowMs - lastTxMs >= txInterval) {
        lastTxMs = nowMs;
        transmitTelemetryPair(nowMs);
    }

    // 5. Periodic recovery & status LED
    attemptRecovery(nowMs);
    updateLed(nowMs);

    // 6. Diagnostic USB summary every 3 s
    if (nowMs - lastStatPrintMs >= 3000) {
        lastStatPrintMs = nowMs;
        Serial.printf("[TX]   seq=%u ack=%lu fail=%lu | AGL=%.2fm P=%.2fhPa | "
                      "T=%.1fC H=%.0f%% | R=%.1f P=%.1f HDG=%.1fdeg (|B|=%.1fuT) | mask=0x%02X\n",
                      packetSeq, (unsigned long)txAckCount, (unsigned long)txFailCount,
                      relAltM, pressureHpa, dhtTempC, dhtHumidity,
                      imu.roll, imu.pitch, mag.headingDeg, mag.fieldUt, buildSensorMask());
    }
}
