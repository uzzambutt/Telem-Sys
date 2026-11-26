/*
 * ============================================================================
 *  ESP32 GROUND STATION RECEIVER (NRF24L01+ PA+LNA -> USB SERIAL PC BRIDGE)
 *
 *  Function:
 *    - Receives paired 32-byte binary NRF24L01+ frames from the UAV ESP32
 *    - Emits unified newline-delimited JSON telemetry over USB Serial (115200)
 *      directly to UAV_GroundStation.exe
 *    - Reads commands from UAV_GroundStation.exe over USB Serial (TARE, CALIB,
 *      MAGCAL, RATE:<hz>, QNH:<hpa>, PA:<LOW|HIGH|MAX>, HELLO) and queues them
 *      as hardware NRF24 ACK Payloads back to the airborne UAV ESP32!
 *
 *  Required Arduino Library (install via Arduino Library Manager):
 *    1. RF24 (by TMRh20)
 * ============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>

#include "config.h"
#include "rf_protocol.h"

RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);
const uint8_t rfPipeAddr[6] = RF_PIPE_ADDRESS;

bool radioOk = false;
uint8_t groundPaLevel = (uint8_t)RF_DEFAULT_PA_LEVEL;

// Frame A + Frame B reassembly buffers
RfFrameA lastA;
RfFrameB lastB;
bool hasA = false;
bool hasB = false;
uint16_t lastEmittedSeq = 0;

// RF link quality tracking
uint16_t prevSeq = 0;
bool hasPrevSeq = false;
uint32_t totalRxPairs = 0;
uint32_t totalLostPairs = 0;
uint8_t lqiHistory[LQI_WINDOW_PACKETS]; // 1 = received, 0 = lost
uint8_t lqiIdx = 0;
uint8_t lqiFilled = 0;
int lastRpd = 0;
unsigned long lastRxMs = 0;

// Command queue for NRF24 ACK Payloads
uint16_t nextCmdId = 1;
String serialCmdBuf;

static void recordLqiSample(uint8_t received) {
    lqiHistory[lqiIdx] = received;
    lqiIdx = (uint8_t)((lqiIdx + 1) % LQI_WINDOW_PACKETS);
    if (lqiFilled < LQI_WINDOW_PACKETS) lqiFilled++;
}

static int computeLqiPct() {
    if (lqiFilled == 0) return 0;
    int sum = 0;
    for (uint8_t i = 0; i < lqiFilled; i++) {
        sum += lqiHistory[i];
    }
    return (sum * 100) / lqiFilled;
}

static bool initRadio() {
    SPI.begin(18, 19, 23, NRF_CSN_PIN);
    if (!radio.begin()) {
        radioOk = false;
        return false;
    }

    radio.setChannel(RF_CHANNEL);
    radio.setDataRate(RF24_250KBPS);
    radio.setCRCLength(RF24_CRC_16);
    radio.setPALevel((rf24_pa_dbm_e)groundPaLevel, true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.setRetries(5, 8);
    radio.openReadingPipe(1, rfPipeAddr);
    radio.startListening();

    radioOk = radio.isChipConnected();
    return radioOk;
}

static void queueRfCommand(uint8_t opcode, int32_t param, const char *name) {
    RfCommand cmd;
    cmd.magic  = RF_CMD_MAGIC;
    cmd.opcode = opcode;
    cmd.cmdId  = nextCmdId++;
    if (nextCmdId == 0) nextCmdId = 1;
    cmd.param  = param;

    if (radioOk) {
        radio.flush_tx(); // Keep newest command ready in ACK payload FIFO
        radio.writeAckPayload(1, &cmd, sizeof(cmd));
    }

    Serial.printf("{\"ack\":\"%s\",\"cmd_id\":%u,\"queued\":%s}\n",
                  name, (unsigned int)cmd.cmdId, radioOk ? "true" : "false");
}

static void handlePcCommand(String cmd) {
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd.equalsIgnoreCase("HELLO") || cmd.equalsIgnoreCase("PING")) {
        Serial.printf("{\"ack\":\"HELLO\",\"bridge\":\"ESP32_NRF24_RX\",\"rf_ok\":%s,\"ch\":%d,\"pa\":%u}\n",
                      radioOk ? "true" : "false", RF_CHANNEL, groundPaLevel);
        return;
    }

    if (cmd.equalsIgnoreCase("TARE")) {
        queueRfCommand(CMD_TARE_ALT, 0, "TARE");
        return;
    }

    if (cmd.equalsIgnoreCase("CALIB")) {
        queueRfCommand(CMD_CALIB_IMU, 0, "CALIB");
        return;
    }

    if (cmd.equalsIgnoreCase("MAGCAL")) {
        queueRfCommand(CMD_CALIB_MAG, 0, "MAGCAL");
        return;
    }

    if (cmd.startsWith("RATE:") || cmd.startsWith("rate:")) {
        int hz = cmd.substring(5).toInt();
        if (hz < 1) hz = 1;
        if (hz > 25) hz = 25;
        queueRfCommand(CMD_SET_RATE, hz, "RATE");
        return;
    }

    if (cmd.startsWith("QNH:") || cmd.startsWith("qnh:")) {
        float q = cmd.substring(4).toFloat();
        if (q >= 850.0f && q <= 1100.0f) {
            queueRfCommand(CMD_SET_QNH, (int32_t)lroundf(q * 100.0f), "QNH");
        }
        return;
    }

    if (cmd.startsWith("PA:") || cmd.startsWith("pa:")) {
        String arg = cmd.substring(3);
        arg.trim();
        int lvl = -1;
        if (arg.equalsIgnoreCase("MIN") || arg == "0")  lvl = 0;
        else if (arg.equalsIgnoreCase("LOW") || arg == "1")  lvl = 1;
        else if (arg.equalsIgnoreCase("HIGH") || arg == "2") lvl = 2;
        else if (arg.equalsIgnoreCase("MAX") || arg == "3")  lvl = 3;

        if (lvl >= 0) {
            groundPaLevel = (uint8_t)lvl;
            if (radioOk) {
                radio.setPALevel((rf24_pa_dbm_e)groundPaLevel, true);
            }
            queueRfCommand(CMD_SET_PA_LEVEL, lvl, "PA");
        }
        return;
    }
}

static void pollPcSerial() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
            handlePcCommand(serialCmdBuf);
            serialCmdBuf = "";
        } else if (c != '\r' && serialCmdBuf.length() < 96) {
            serialCmdBuf += c;
        }
    }
}

static void emitJsonTelemetry() {
    if (!hasA) return;

    // Track sequence continuity for LQI %
    if (hasPrevSeq) {
        uint16_t delta = (uint16_t)(lastA.seq - prevSeq);
        if (delta > 1 && delta < 50) {
            uint16_t missed = (uint16_t)(delta - 1);
            totalLostPairs += missed;
            for (uint16_t i = 0; i < missed; i++) recordLqiSample(0);
        }
    }
    prevSeq = lastA.seq;
    hasPrevSeq = true;
    totalRxPairs++;
    recordLqiSample(1);

    float presHpa = lastA.pressurePa / 100.0f;
    float altAsl  = lastA.altAslCm / 100.0f;
    float altAgl  = lastA.altAglCm / 100.0f;
    float vspeed  = lastA.vspeedCms / 100.0f;
    float roll    = lastA.rollCdeg / 100.0f;
    float pitch   = lastA.pitchCdeg / 100.0f;
    float yaw     = lastA.yawCdeg / 100.0f;
    float heading = lastA.headingCdeg / 100.0f;

    float ax = hasB ? (lastB.axMg / 1000.0f) : 0.0f;
    float ay = hasB ? (lastB.ayMg / 1000.0f) : 0.0f;
    float az = hasB ? (lastB.azMg / 1000.0f) : 1.0f;
    float gx = hasB ? (lastB.gxScaled / 50.0f) : 0.0f;
    float gy = hasB ? (lastB.gyScaled / 50.0f) : 0.0f;
    float gz = hasB ? (lastB.gzScaled / 50.0f) : 0.0f;
    float mx = hasB ? (lastB.magX_dUt / 10.0f) : 0.0f;
    float my = hasB ? (lastB.magY_dUt / 10.0f) : 0.0f;
    float mz = hasB ? (lastB.magZ_dUt / 10.0f) : 0.0f;
    float magB = sqrtf(mx * mx + my * my + mz * mz);
    float bmpT = hasB ? (lastB.bmpTempC100 / 100.0f) : 0.0f;
    float dhtT = hasB ? (lastB.dhtTempC10 / 10.0f) : 0.0f;
    float hum  = hasB ? (lastB.dhtHumP10 / 10.0f) : 0.0f;
    float imuT = hasB ? (lastB.imuTempC100 / 100.0f) : 0.0f;
    float totG = hasB ? (lastB.totalGMg / 1000.0f) : 1.0f;

    int lqi = computeLqiPct();

    char out[512];
    int len = snprintf(
        out, sizeof(out),
        "{\"seq\":%u,\"ms\":%lu,"
        "\"bmp_t\":%.2f,\"pres\":%.2f,\"alt\":%.2f,\"agl\":%.2f,\"vs\":%.2f,"
        "\"dht_t\":%.1f,\"hum\":%.1f,"
        "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
        "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
        "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
        "\"g\":%.2f,\"imu_t\":%.2f,"
        "\"mx\":%.1f,\"my\":%.1f,\"mz\":%.1f,\"mag_b\":%.1f,\"hdg\":%.2f,"
        "\"lqi\":%d,\"rpd\":%d,\"pa\":%u,\"ok\":%u,\"rate\":%u}\n",
        (unsigned int)lastA.seq,
        (unsigned long)lastA.uptimeMs,
        bmpT, presHpa, altAsl, altAgl, vspeed,
        dhtT, hum,
        ax, ay, az,
        gx, gy, gz,
        roll, pitch, yaw,
        totG, imuT,
        mx, my, mz, magB, heading,
        lqi, lastRpd, (unsigned int)lastA.txPowerLvl,
        (unsigned int)lastA.sensorMask,
        (unsigned int)lastA.rateHz
    );

    if (len > 0 && len < (int)sizeof(out)) {
        Serial.write((const uint8_t *)out, (size_t)len);
    }

    lastEmittedSeq = lastA.seq;
}

void setup() {
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, HIGH);

    Serial.begin(PC_SERIAL_BAUD);
    delay(400);

    if (initRadio()) {
        Serial.printf("{\"ack\":\"BOOT\",\"bridge\":\"ESP32_NRF24_RX\",\"rf_ok\":true,\"ch\":%d,\"pa\":%u}\n",
                      RF_CHANNEL, groundPaLevel);
    } else {
        Serial.println(F("{\"ack\":\"BOOT\",\"bridge\":\"ESP32_NRF24_RX\",\"rf_ok\":false,\"err\":\"NRF24_NOT_FOUND\"}"));
    }

    digitalWrite(STATUS_LED_PIN, LOW);
}

void loop() {
    pollPcSerial();

    if (!radioOk) {
        static unsigned long lastRetryMs = 0;
        if (millis() - lastRetryMs >= 3000) {
            lastRetryMs = millis();
            if (initRadio()) {
                Serial.printf("{\"ack\":\"RF_RECOVERED\",\"ch\":%d,\"pa\":%u}\n",
                              RF_CHANNEL, groundPaLevel);
            }
        }
        return;
    }

    uint8_t pipeNum = 0;
    while (radio.available(&pipeNum)) {
        uint8_t len = radio.getDynamicPayloadSize();
        if (len == 0 || len > 32) {
            radio.flush_rx();
            break;
        }

        uint8_t buf[32];
        radio.read(buf, len);
        lastRpd = radio.testRPD() ? 1 : 0;
        lastRxMs = millis();

        if (len == sizeof(RfFrameA) && buf[0] == RF_FRAME_TYPE_A) {
            // If a previous Frame A arrived without Frame B, emit it before overwriting
            if (hasA && lastA.seq != lastEmittedSeq) {
                emitJsonTelemetry();
            }
            memcpy(&lastA, buf, sizeof(RfFrameA));
            hasA = true;
            if (hasB && lastB.seq == lastA.seq) {
                emitJsonTelemetry();
            }
        } else if (len == sizeof(RfFrameB) && buf[0] == RF_FRAME_TYPE_B) {
            memcpy(&lastB, buf, sizeof(RfFrameB));
            hasB = true;
            if (hasA && lastA.seq == lastB.seq && lastA.seq != lastEmittedSeq) {
                emitJsonTelemetry();
            }
        }

        digitalWrite(STATUS_LED_PIN, HIGH);
    }

    // Turn off RX activity LED after brief pulse
    if (millis() - lastRxMs > 40) {
        digitalWrite(STATUS_LED_PIN, LOW);
    }
}
