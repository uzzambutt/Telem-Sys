/*
 * ============================================================================
 *  ESP32 GROUND STATION RECEIVER (ESP-NOW LONG RANGE -> USB SERIAL PC BRIDGE)
 *
 *  Function:
 *    - Receives atomic 110-byte ESP-NOW Long Range telemetry packets directly
 *      using the ESP32's built-in 2.4 GHz radio (no external RF wiring needed!)
 *    - Captures real per-packet RSSI (dBm) and rolling Link Quality (LQI %)
 *    - Streams unified newline-delimited JSON over USB Serial (115200 baud)
 *      directly to UAV_GroundStation.exe
 *    - Forwards commands from UAV_GroundStation.exe (TARE, CALIB, MAGCAL,
 *      RATE:<hz>, QNH:<hpa>, PA:<MIN|LOW|HIGH|MAX>, HELLO) to the UAV ESP32
 *      over ESP-NOW with triple-burst redundancy & CRC-16 protection!
 *
 *  Required Arduino Libraries:
 *    NONE! Uses built-in ESP32 Arduino Core WiFi / ESP-NOW libraries only.
 * ============================================================================
 */

#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>

#include "config.h"
#include "espnow_protocol.h"

static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

bool espNowOk = false;
uint8_t groundTxPowerLvl = DEFAULT_TX_POWER_LVL;

// Thread-safe RX buffer (Core 0 Wi-Fi callback -> Core 1 loop)
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool hasPendingPkt = false;
EspNowTelemetryPacket pendingPkt;
volatile int pendingRssiDbm = -50;
volatile int lastPromiscRssi = -50;

// Link quality tracking
uint32_t prevSeq = 0;
bool hasPrevSeq = false;
uint8_t lqiHistory[LQI_WINDOW_PACKETS];
uint8_t lqiIdx = 0;
uint8_t lqiFilled = 0;
unsigned long lastRxMs = 0;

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

// --- Core 2.x Promiscuous RSSI Hook (Core 3.x reads info->rx_ctrl->rssi directly) ---
#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
static void onPromiscuousRx(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT) return;
    const wifi_promiscuous_pkt_t *ppkt = (const wifi_promiscuous_pkt_t *)buf;
    if (ppkt) {
        lastPromiscRssi = ppkt->rx_ctrl.rssi;
    }
}
#endif

static void handleIncomingTelemetry(const uint8_t *data, int len, int rssiDbm) {
    if (!data || len != (int)sizeof(EspNowTelemetryPacket)) return;

    EspNowTelemetryPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    if (pkt.magic != ESPNOW_MAGIC || pkt.pktType != PKT_TYPE_TELEMETRY) return;

    uint16_t expectedCrc = calcCrc16((const uint8_t *)&pkt, sizeof(pkt) - sizeof(pkt.crc16));
    if (pkt.crc16 != expectedCrc) return;

    portENTER_CRITICAL(&rxMux);
    memcpy(&pendingPkt, &pkt, sizeof(pkt));
    pendingRssiDbm = rssiDbm;
    hasPendingPkt = true;
    portEXIT_CRITICAL(&rxMux);
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    int rssi = (info && info->rx_ctrl) ? info->rx_ctrl->rssi : -50;
    handleIncomingTelemetry(data, len, rssi);
}
#else
static void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
    (void)mac;
    handleIncomingTelemetry(data, len, lastPromiscRssi);
}
#endif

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
#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
    esp_wifi_set_promiscuous_rx_cb(onPromiscuousRx);
#else
    esp_wifi_set_promiscuous(false);
#endif
    esp_wifi_set_max_tx_power(txPowerLevelToQuarterDbm(groundTxPowerLvl));

    if (esp_now_init() != ESP_OK) {
        espNowOk = false;
        return false;
    }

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

static void sendEspNowCommand(uint8_t opcode, int32_t param, const char *name) {
    EspNowCommandPacket cmd;
    cmd.magic   = ESPNOW_MAGIC;
    cmd.pktType = PKT_TYPE_COMMAND;
    cmd.opcode  = opcode;
    cmd.cmdId   = nextCmdId++;
    if (nextCmdId == 0) nextCmdId = 1;
    cmd.param   = param;
    cmd.crc16   = calcCrc16((const uint8_t *)&cmd, sizeof(cmd) - sizeof(cmd.crc16));

    bool sentOk = false;
    if (espNowOk) {
        // Send 3 rapid bursts (UAV deduplicates by cmdId) for reliable delivery at long range
        for (int i = 0; i < 3; i++) {
            if (esp_now_send(BROADCAST_MAC, (const uint8_t *)&cmd, sizeof(cmd)) == ESP_OK) {
                sentOk = true;
            }
            delay(10);
        }
    }

    Serial.printf("{\"ack\":\"%s\",\"cmd_id\":%u,\"sent\":%s}\n",
                  name, (unsigned int)cmd.cmdId, sentOk ? "true" : "false");
}

static void handlePcCommand(String cmd) {
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd.equalsIgnoreCase("HELLO") || cmd.equalsIgnoreCase("PING")) {
        Serial.printf("{\"ack\":\"HELLO\",\"bridge\":\"ESP32_ESPNOW_RX\",\"rf_ok\":%s,\"mode\":\"%s\",\"ch\":%d,\"pa\":%u,\"mac\":\"%s\"}\n",
                      espNowOk ? "true" : "false",
                      ESPNOW_LONG_RANGE_MODE ? "LR" : "STD",
                      ESPNOW_CHANNEL, groundTxPowerLvl, WiFi.macAddress().c_str());
        return;
    }

    if (cmd.equalsIgnoreCase("TARE")) {
        sendEspNowCommand(CMD_TARE_ALT, 0, "TARE");
        return;
    }

    if (cmd.equalsIgnoreCase("CALIB")) {
        sendEspNowCommand(CMD_CALIB_IMU, 0, "CALIB");
        return;
    }

    if (cmd.equalsIgnoreCase("MAGCAL")) {
        sendEspNowCommand(CMD_CALIB_MAG, 0, "MAGCAL");
        return;
    }

    if (cmd.equalsIgnoreCase("ALIGN_NOSE")) {
        sendEspNowCommand(CMD_ALIGN_NOSE, 0, "ALIGN_NOSE");
        return;
    }

    if (cmd.equalsIgnoreCase("ROT90")) {
        sendEspNowCommand(CMD_SET_YAW_OFF, 9999, "ROT90");
        return;
    }

    if (cmd.startsWith("YAW:") || cmd.startsWith("yaw:")) {
        float deg = cmd.substring(4).toFloat();
        while (deg < 0.0f) deg += 360.0f;
        while (deg >= 360.0f) deg -= 360.0f;
        sendEspNowCommand(CMD_SET_YAW_OFF, (int32_t)lroundf(deg * 10.0f), "YAW");
        return;
    }

    if (cmd.startsWith("RATE:") || cmd.startsWith("rate:")) {
        int hz = cmd.substring(5).toInt();
        if (hz < 1) hz = 1;
        if (hz > 25) hz = 25;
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
            esp_wifi_set_max_tx_power(txPowerLevelToQuarterDbm(groundTxPowerLvl));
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

static void emitJsonTelemetry(const EspNowTelemetryPacket &p, int rssiDbm) {
    if (hasPrevSeq && p.seq > prevSeq) {
        uint32_t delta = p.seq - prevSeq;
        if (delta > 1 && delta < 50) {
            for (uint32_t i = 0; i < delta - 1; i++) recordLqiSample(0);
        }
    }
    prevSeq = p.seq;
    hasPrevSeq = true;
    recordLqiSample(1);

    int lqi = computeLqiPct();

    char out[540];
    int len = snprintf(
        out, sizeof(out),
        "{\"seq\":%lu,\"ms\":%lu,"
        "\"bmp_t\":%.2f,\"pres\":%.2f,\"alt\":%.2f,\"agl\":%.2f,\"vs\":%.2f,"
        "\"dht_t\":%.1f,\"hum\":%.1f,"
        "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
        "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
        "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
        "\"g\":%.2f,\"imu_t\":%.2f,"
        "\"mx\":%.1f,\"my\":%.1f,\"mz\":%.1f,\"mag_b\":%.1f,\"hdg\":%.2f,"
        "\"lqi\":%d,\"rssi\":%d,\"pa\":%u,\"ok\":%u,\"rate\":%u}\n",
        (unsigned long)p.seq,
        (unsigned long)p.uptimeMs,
        p.bmpTempC, p.pressureHpa, p.altAslM, p.altAglM, p.vspeedMs,
        p.dhtTempC, p.dhtHumidity,
        p.ax, p.ay, p.az,
        p.gx, p.gy, p.gz,
        p.roll, p.pitch, p.yaw,
        p.totalG, p.imuTempC,
        p.mx, p.my, p.mz, p.magFieldUt, p.headingDeg,
        lqi, rssiDbm, (unsigned int)p.txPowerLvl,
        (unsigned int)p.sensorMask,
        (unsigned int)p.rateHz
    );

    if (len > 0 && len < (int)sizeof(out)) {
        Serial.write((const uint8_t *)out, (size_t)len);
    }
}

void setup() {
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, HIGH);

    Serial.begin(PC_SERIAL_BAUD);
    delay(400);

    if (initEspNow()) {
        Serial.printf("{\"ack\":\"BOOT\",\"bridge\":\"ESP32_ESPNOW_RX\",\"rf_ok\":true,\"mode\":\"%s\",\"ch\":%d,\"pa\":%u,\"mac\":\"%s\"}\n",
                      ESPNOW_LONG_RANGE_MODE ? "LR" : "STD",
                      ESPNOW_CHANNEL, groundTxPowerLvl, WiFi.macAddress().c_str());
    } else {
        Serial.println(F("{\"ack\":\"BOOT\",\"bridge\":\"ESP32_ESPNOW_RX\",\"rf_ok\":false,\"err\":\"ESPNOW_INIT_FAILED\"}"));
    }

    digitalWrite(STATUS_LED_PIN, LOW);
}

void loop() {
    pollPcSerial();

    if (hasPendingPkt) {
        EspNowTelemetryPacket pkt;
        int rssi;
        portENTER_CRITICAL(&rxMux);
        memcpy(&pkt, &pendingPkt, sizeof(pkt));
        rssi = pendingRssiDbm;
        hasPendingPkt = false;
        portEXIT_CRITICAL(&rxMux);

        lastRxMs = millis();
        digitalWrite(STATUS_LED_PIN, HIGH);
        emitJsonTelemetry(pkt, rssi);
    }

    if (millis() - lastRxMs > 40) {
        digitalWrite(STATUS_LED_PIN, LOW);
    }
}
