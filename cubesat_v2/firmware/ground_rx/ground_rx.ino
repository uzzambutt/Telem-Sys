/*
 * ============================================================================
 *  CUBESAT v2 GROUND STATION RECEIVER (ESP-NOW LR-250K + 3x FEC USB BRIDGE)
 *
 *  Function:
 *    - Zero external radio wiring needed (plug ESP32 directly into PC via USB)
 *    - Locks ESP-NOW Long Range PHY @ 250 kbps (WIFI_PS_NONE, +20 dBm)
 *    - 4-slot thread-safe RX ring queue (Core 0 Wi-Fi -> Core 1 loop)
 *    - Automatically unpacks 3-sample FEC sliding windows, healing up to 2
 *      consecutive lost RF frames seamlessly in exact chronological order!
 *    - Emits unified JSON telemetry with real per-packet RSSI (dBm), raw RF
 *      LQI (%), FEC-healed sample count, and forwards PC commands via 4x burst
 *
 *  Required Arduino Libraries: NONE (built-in ESP32 Arduino Core only)
 * ============================================================================
 */

#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>

#include "config.h"
#include "cubesat_protocol.h"

static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

bool espNowOk = false;
uint8_t groundTxPowerLvl = DEFAULT_TX_POWER_LVL;

// 4-slot lock-guarded RX ring queue (prevents overwriting back-to-back packets)
#define RX_RING_SIZE 4
struct RxSlot {
    CubeSatFecPacket pkt;
    int rssiDbm;
};
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
RxSlot rxRing[RX_RING_SIZE];
volatile uint8_t rxHead = 0;
volatile uint8_t rxTail = 0;
volatile int lastPromiscRssi = -50;

// FEC reassembly & RF link quality state
uint32_t lastEmittedSeq = 0;
uint32_t lastRfNewestSeq = 0;
bool hasRfSeq = false;
uint32_t totalFecHealed = 0;

uint8_t lqiRing[LQI_WINDOW_PACKETS];
uint8_t lqiIdx = 0;
uint8_t lqiFilled = 0;
unsigned long lastRxMs = 0;

uint16_t nextCmdId = 1;
String serialCmdBuf;

static void recordRfLqi(uint8_t ok) {
    lqiRing[lqiIdx] = ok;
    lqiIdx = (uint8_t)((lqiIdx + 1) % LQI_WINDOW_PACKETS);
    if (lqiFilled < LQI_WINDOW_PACKETS) lqiFilled++;
}

static int computeRfLqiPct() {
    if (lqiFilled == 0) return 0;
    int sum = 0;
    for (uint8_t i = 0; i < lqiFilled; i++) sum += lqiRing[i];
    return (sum * 100) / lqiFilled;
}

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
static void onPromiscuousRx(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT) return;
    const wifi_promiscuous_pkt_t *ppkt = (const wifi_promiscuous_pkt_t *)buf;
    if (ppkt) lastPromiscRssi = ppkt->rx_ctrl.rssi;
}
#endif

static void enqueueIncoming(const uint8_t *data, int len, int rssiDbm) {
    if (!data || len != (int)sizeof(CubeSatFecPacket)) return;

    CubeSatFecPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    if (pkt.magic != CSAT_MAGIC || pkt.pktType != CSAT_PKT_TELEMETRY_FEC) return;
    if (pkt.sampleCount == 0 || pkt.sampleCount > CSAT_FEC_DEPTH) return;
    if (pkt.crc16 != csatCrc16((const uint8_t *)&pkt, sizeof(pkt) - sizeof(pkt.crc16))) return;

    portENTER_CRITICAL(&rxMux);
    uint8_t nextHead = (uint8_t)((rxHead + 1) % RX_RING_SIZE);
    if (nextHead != rxTail) {
        memcpy(&rxRing[rxHead].pkt, &pkt, sizeof(pkt));
        rxRing[rxHead].rssiDbm = rssiDbm;
        rxHead = nextHead;
    }
    portEXIT_CRITICAL(&rxMux);
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    int rssi = (info && info->rx_ctrl) ? info->rx_ctrl->rssi : -50;
    enqueueIncoming(data, len, rssi);
}
#else
static void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
    (void)mac;
    enqueueIncoming(data, len, lastPromiscRssi);
}
#endif

static bool initEspNow() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    delay(50);

    esp_wifi_set_ps(WIFI_PS_NONE);

#if ESPNOW_LONG_RANGE_250K
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
#else
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
#endif

    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
    esp_wifi_set_promiscuous_rx_cb(onPromiscuousRx);
#else
    esp_wifi_set_promiscuous(false);
#endif
    esp_wifi_set_max_tx_power(csatPowerToQuarterDbm(groundTxPowerLvl));

#if ESPNOW_LONG_RANGE_250K && (!defined(ESP_IDF_VERSION) || ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 1, 4))
    esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_LORA_250K);
#endif

    if (esp_now_init() != ESP_OK) {
        espNowOk = false;
        return false;
    }

    esp_now_register_recv_cb(onDataRecv);

    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, BROADCAST_MAC, 6);
    peerInfo.channel = 0;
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

static void sendEspNowCommand(uint8_t opcode, int32_t param, const char *name) {
    CubeSatCommandPacket cmd;
    cmd.magic   = CSAT_MAGIC;
    cmd.pktType = CSAT_PKT_COMMAND;
    cmd.opcode  = opcode;
    cmd.cmdId   = nextCmdId++;
    if (nextCmdId == 0) nextCmdId = 1;
    cmd.param   = param;
    cmd.crc16   = csatCrc16((const uint8_t *)&cmd, sizeof(cmd) - sizeof(cmd.crc16));

    bool sentOk = false;
    if (espNowOk) {
        // 4x burst for reliable long-range uplink (CubeSat deduplicates by cmdId)
        for (int i = 0; i < 4; i++) {
            if (esp_now_send(BROADCAST_MAC, (const uint8_t *)&cmd, sizeof(cmd)) == ESP_OK) {
                sentOk = true;
            }
            delay(8);
        }
    }

    Serial.printf("{\"ack\":\"%s\",\"cmd_id\":%u,\"sent\":%s}\n",
                  name, (unsigned int)cmd.cmdId, sentOk ? "true" : "false");
}

static void handlePcCommand(String cmd) {
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd.equalsIgnoreCase("HELLO") || cmd.equalsIgnoreCase("PING")) {
        Serial.printf("{\"ack\":\"HELLO\",\"bridge\":\"CUBESAT_V2_RX\",\"rf_ok\":%s,\"mode\":\"%s\",\"ch\":%d,\"pa\":%u,\"fec\":%d,\"mac\":\"%s\"}\n",
                      espNowOk ? "true" : "false",
                      ESPNOW_LONG_RANGE_250K ? "LR-250K" : "STD",
                      ESPNOW_CHANNEL, groundTxPowerLvl, CSAT_FEC_DEPTH, WiFi.macAddress().c_str());
        return;
    }

    if (cmd.equalsIgnoreCase("TARE"))       { sendEspNowCommand(CMD_TARE_ALT, 0, "TARE"); return; }
    if (cmd.equalsIgnoreCase("CALIB"))      { sendEspNowCommand(CMD_CALIB_IMU, 0, "CALIB"); return; }
    if (cmd.equalsIgnoreCase("ALIGN_NOSE")) { sendEspNowCommand(CMD_ALIGN_NOSE, 0, "ALIGN_NOSE"); return; }
    if (cmd.equalsIgnoreCase("ROT90"))      { sendEspNowCommand(CMD_SET_YAW_OFF, 9999, "ROT90"); return; }

    if (cmd.startsWith("YAW:") || cmd.startsWith("yaw:")) {
        float deg = cmd.substring(4).toFloat();
        while (deg < 0.0f) deg += 360.0f;
        while (deg >= 360.0f) deg -= 360.0f;
        sendEspNowCommand(CMD_SET_YAW_OFF, (int32_t)lroundf(deg * 10.0f), "YAW");
        return;
    }

    if (cmd.startsWith("RATE:") || cmd.startsWith("rate:")) {
        int hz = cmd.substring(5).toInt();
        if (hz < 2) hz = 2;
        if (hz > 20) hz = 20;
        sendEspNowCommand(CMD_SET_RATE, hz, "RATE");
        return;
    }

    if (cmd.startsWith("QNH:") || cmd.startsWith("qnh:")) {
        float q = cmd.substring(4).toFloat();
        if (q >= 850.0f && q <= 1100.0f) {
            sendEspNowCommand(CMD_SET_QNH, (int32_t)lroundf(q * 100.0f), "QNH");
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
            groundTxPowerLvl = (uint8_t)lvl;
            esp_wifi_set_max_tx_power(csatPowerToQuarterDbm(groundTxPowerLvl));
            sendEspNowCommand(CMD_SET_TX_POWER, lvl, "PA");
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

static void emitSampleJson(const CubeSatSample &s, int rssiDbm, int lqiPct,
                           uint8_t rateHz, uint8_t paLvl, int fecHealedFlag) {
    char out[480];
    int len = snprintf(
        out, sizeof(out),
        "{\"seq\":%lu,\"ms\":%lu,"
        "\"bmp_t\":%.2f,\"pres\":%.2f,\"alt\":%.2f,\"agl\":%.2f,\"vs\":%.2f,"
        "\"dht_t\":%.1f,\"hum\":%.1f,"
        "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
        "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
        "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
        "\"g\":%.2f,\"vib\":%.3f,\"imu_t\":%.2f,"
        "\"lqi\":%d,\"rssi\":%d,\"pa\":%u,\"fec\":%d,\"fec_tot\":%lu,\"ok\":%u,\"rate\":%u}\n",
        (unsigned long)s.seq,
        (unsigned long)s.uptimeMs,
        s.bmpTempC100 / 100.0f,
        s.pressurePa / 100.0f,
        s.altAslCm / 100.0f,
        s.altAglCm / 100.0f,
        s.vspeedCms / 100.0f,
        s.dhtTempC10 / 10.0f,
        s.dhtHumP10 / 10.0f,
        s.axMg / 1000.0f, s.ayMg / 1000.0f, s.azMg / 1000.0f,
        s.gx50 / 50.0f, s.gy50 / 50.0f, s.gz50 / 50.0f,
        s.rollCdeg / 100.0f, s.pitchCdeg / 100.0f, s.yawCdeg / 100.0f,
        s.totalGMg / 1000.0f,
        s.vibRmsMg / 1000.0f,
        s.imuTempC100 / 100.0f,
        lqiPct, rssiDbm, (unsigned int)paLvl,
        fecHealedFlag, (unsigned long)totalFecHealed,
        (unsigned int)s.sensorMask,
        (unsigned int)rateHz
    );
    if (len > 0 && len < (int)sizeof(out)) {
        Serial.write((const uint8_t *)out, (size_t)len);
    }
}

static void processFecPacket(const CubeSatFecPacket &pkt, int rssiDbm) {
    uint32_t newestSeq = pkt.samples[pkt.sampleCount - 1].seq;

    // Reset sequence state cleanly if CubeSat rebooted (seq jumped backwards)
    if (hasRfSeq && newestSeq + 10 < lastRfNewestSeq) {
        lastEmittedSeq = 0;
        hasRfSeq = false;
    }

    // Track raw RF frame delivery for LQI %
    if (hasRfSeq && newestSeq > lastRfNewestSeq) {
        uint32_t rfGap = newestSeq - lastRfNewestSeq;
        if (rfGap > 1 && rfGap < 50) {
            for (uint32_t k = 0; k < rfGap - 1; k++) recordRfLqi(0);
        }
    }
    lastRfNewestSeq = newestSeq;
    hasRfSeq = true;
    recordRfLqi(1);

    int lqiPct = computeRfLqiPct();

    // Emit any sample in the 3-sample sliding window that hasn't been emitted yet!
    // Samples before the newest index are FEC-healed recoveries of lost RF frames.
    bool hadPriorSample = (lastEmittedSeq > 0);
    for (uint8_t i = 0; i < pkt.sampleCount; i++) {
        const CubeSatSample &s = pkt.samples[i];
        if (s.seq > lastEmittedSeq) {
            int healed = (hadPriorSample && i < pkt.sampleCount - 1) ? 1 : 0;
            if (healed) totalFecHealed++;
            emitSampleJson(s, rssiDbm, lqiPct, pkt.rateHz, pkt.txPowerLvl, healed);
            lastEmittedSeq = s.seq;
        }
    }
}

void setup() {
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, HIGH);

    Serial.begin(PC_SERIAL_BAUD);
    delay(400);

    if (initEspNow()) {
        Serial.printf("{\"ack\":\"BOOT\",\"bridge\":\"CUBESAT_V2_RX\",\"rf_ok\":true,\"mode\":\"%s\",\"ch\":%d,\"pa\":%u,\"fec\":%d,\"mac\":\"%s\"}\n",
                      ESPNOW_LONG_RANGE_250K ? "LR-250K" : "STD",
                      ESPNOW_CHANNEL, groundTxPowerLvl, CSAT_FEC_DEPTH, WiFi.macAddress().c_str());
    } else {
        Serial.println(F("{\"ack\":\"BOOT\",\"bridge\":\"CUBESAT_V2_RX\",\"rf_ok\":false,\"err\":\"ESPNOW_INIT_FAILED\"}"));
    }

    digitalWrite(STATUS_LED_PIN, LOW);
}

void loop() {
    pollPcSerial();

    while (rxTail != rxHead) {
        RxSlot slot;
        portENTER_CRITICAL(&rxMux);
        memcpy(&slot, &rxRing[rxTail], sizeof(slot));
        rxTail = (uint8_t)((rxTail + 1) % RX_RING_SIZE);
        portEXIT_CRITICAL(&rxMux);

        lastRxMs = millis();
        digitalWrite(STATUS_LED_PIN, HIGH);
        processFecPacket(slot.pkt, slot.rssiDbm);
    }

    if (millis() - lastRxMs > 35) {
        digitalWrite(STATUS_LED_PIN, LOW);
    }
}
