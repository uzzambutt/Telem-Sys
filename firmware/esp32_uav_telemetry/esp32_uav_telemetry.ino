/*
 * ============================================================================
 *  ESP32 UAV TELEMETRY SYSTEM
 *  Sensors : BMP280 (I2C Barometer/Altimeter)
 *            DHT11  (Digital Temp & Humidity)
 *            MPU6050 (I2C 6-Axis IMU: Accelerometer + Gyroscope)
 *  Link    : Wi-Fi (SoftAP or Station) -> Dual UDP (4210) + TCP (4211)
 *  Protocol: Newline-delimited JSON telemetry + remote commands (TARE, CALIB,
 *            RATE:<hz>, QNH:<hpa>, HELLO)
 *
 *  Required Arduino Libraries (install via Arduino Library Manager):
 *    1. Adafruit BMP280 Library  (by Adafruit)
 *    2. DHT sensor library       (by Adafruit)
 *    (MPU6050 uses the built-in mpu6050_driver.h - no extra library needed!)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>

#include "config.h"
#include "mpu6050_driver.h"

// --- Hardware Instances -----------------------------------------------------
Adafruit_BMP280 bmp;
DHT dht(DHT_PIN, DHT_TYPE);
Mpu6050Driver imu;

// --- Networking Instances ---------------------------------------------------
WiFiUDP udp;
WiFiServer tcpServer(TCP_TELEMETRY_PORT);
WiFiClient tcpClient;

IPAddress registeredGsIp(0, 0, 0, 0);
uint16_t registeredGsPort = UDP_TELEMETRY_PORT;
unsigned long lastGsHelloMs = 0;

IPAddress staticGsIp(0, 0, 0, 0);
bool hasStaticGsIp = false;

// --- Telemetry State --------------------------------------------------------
bool bmpOk = false;
bool dhtOk = false;
uint8_t bmpAddr = 0;

float seaLevelHpa = DEFAULT_SEA_LEVEL_HPA;
float bmpTempC = 0.0f;
float pressureHpa = 1013.25f;
float rawAltM = 0.0f;
float baseAltM = 0.0f;
float relAltM = 0.0f;
float prevRelAltM = 0.0f;
float vspeedMs = 0.0f;
unsigned long lastBmpReadMs = 0;

float dhtTempC = 0.0f;
float dhtHumidity = 0.0f;
unsigned long lastDhtReadMs = 0;
unsigned long lastDhtGoodMs = 0;

uint32_t packetSeq = 0;
int telemetryRateHz = DEFAULT_TELEMETRY_HZ;

unsigned long lastImuUpdateMs = 0;
unsigned long lastTelemetryMs = 0;
unsigned long lastRecoveryMs = 0;
unsigned long lastStatusPrintMs = 0;
unsigned long lastLedToggleMs = 0;
bool ledState = false;

String tcpCmdBuffer;

// --- Helpers ----------------------------------------------------------------
static float safeFloat(float v) {
    return (isnan(v) || isinf(v)) ? 0.0f : v;
}

static IPAddress getBroadcastIp() {
#if WIFI_AP_MODE
    IPAddress ip = WiFi.softAPIP();
    return IPAddress(ip[0], ip[1], ip[2], 255);
#else
    if (WiFi.status() == WL_CONNECTED) {
        return WiFi.broadcastIP();
    }
    return IPAddress(255, 255, 255, 255);
#endif
}

static int getWifiRssi() {
#if WIFI_AP_MODE
    wifi_sta_list_t staList;
    memset(&staList, 0, sizeof(staList));
    if (esp_wifi_ap_get_sta_list(&staList) == ESP_OK && staList.num > 0) {
        return staList.sta[0].rssi;
    }
    return 0;
#else
    return (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : -100;
#endif
}

static uint8_t getSensorHealthMask() {
    uint8_t mask = 0;
    if (bmpOk)           mask |= 0x01;  // bit 0: BMP280
    if (dhtOk)           mask |= 0x02;  // bit 1: DHT11
    if (imu.isHealthy()) mask |= 0x04;  // bit 2: MPU6050
    return mask;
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

    if (!bmpOk) {
        return false;
    }

    // Ultra-high resolution pressure + IIR filter to smooth propwash/wind noise
    bmp.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,
        Adafruit_BMP280::SAMPLING_X16,
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_63
    );

    delay(100);
    // Average 10 startup samples for accurate ground-level (AGL) tare
    float altSum = 0.0f;
    int valid = 0;
    for (int i = 0; i < 10; i++) {
        float a = bmp.readAltitude(seaLevelHpa);
        if (!isnan(a) && !isinf(a)) {
            altSum += a;
            valid++;
        }
        delay(25);
    }
    if (valid > 0) {
        baseAltM = altSum / valid;
        rawAltM = baseAltM;
        relAltM = 0.0f;
        prevRelAltM = 0.0f;
        vspeedMs = 0.0f;
    }
    return true;
}

static void sampleBmp280(unsigned long nowMs) {
    if (!bmpOk) return;
    if (nowMs - lastBmpReadMs < BMP_READ_INTERVAL_MS) return;

    float dt = (lastBmpReadMs == 0) ? 0.05f : (nowMs - lastBmpReadMs) * 0.001f;
    lastBmpReadMs = nowMs;

    float t = bmp.readTemperature();
    float pPa = bmp.readPressure();
    float pHpa = pPa / 100.0f;

    if (isnan(t) || isnan(pHpa) || pHpa < 300.0f || pHpa > 1200.0f) {
        bmpOk = false;
        return;
    }

    bmpTempC = t;
    pressureHpa = pHpa;
    rawAltM = 44330.0f * (1.0f - powf(pressureHpa / seaLevelHpa, 0.1903f));
    relAltM = rawAltM - baseAltM;

    if (dt > 0.01f && dt < 2.0f) {
        float instantVs = (relAltM - prevRelAltM) / dt;
        // Exponential smoothing for clean vertical speed (m/s)
        vspeedMs = 0.80f * vspeedMs + 0.20f * instantVs;
    }
    prevRelAltM = relAltM;
}

static void sampleDht11(unsigned long nowMs) {
    if (nowMs - lastDhtReadMs < DHT_READ_INTERVAL_MS) return;
    lastDhtReadMs = nowMs;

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

static void attemptSensorRecovery(unsigned long nowMs) {
    if (nowMs - lastRecoveryMs < 4000) return;
    lastRecoveryMs = nowMs;

    if (!bmpOk) {
        if (initBmp280()) {
            Serial.printf("[RECOVERY] BMP280 restored at 0x%02X\n", bmpAddr);
        }
    }
    if (!imu.isHealthy()) {
        if (imu.begin(Wire)) {
            Serial.printf("[RECOVERY] MPU6050 restored at 0x%02X\n", imu.address());
        }
    }
}

// --- Wi-Fi Setup ------------------------------------------------------------
static void setupWiFi() {
    WiFi.persistent(false);

#if WIFI_AP_MODE
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL, 0, AP_MAX_CLIENTS);
    delay(200);
    Serial.println(F("[WIFI] SoftAP Started"));
    Serial.printf("       SSID : %s\n", AP_SSID);
    Serial.printf("       PASS : %s\n", AP_PASSWORD);
    Serial.printf("       IP   : %s\n", WiFi.softAPIP().toString().c_str());
#else
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(STA_SSID, STA_PASSWORD);
    Serial.printf("[WIFI] Connecting to '%s'", STA_SSID);

    unsigned long startMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < STA_CONNECT_TIMEOUT_MS) {
        delay(250);
        Serial.print('.');
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[WIFI] Connected! ESP32 IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println(F("[WIFI] Connection timed out; will continue retrying in background."));
    }

    if (strlen(GS_STATIC_IP) > 0) {
        hasStaticGsIp = staticGsIp.fromString(GS_STATIC_IP);
        if (hasStaticGsIp) {
            Serial.printf("[WIFI] Static Ground Station IP: %s\n", staticGsIp.toString().c_str());
        }
    }
#endif

    udp.begin(UDP_TELEMETRY_PORT);
    tcpServer.begin();
    tcpServer.setNoDelay(true);

    Serial.printf("[NET]  UDP Telemetry/Cmd Port : %d\n", UDP_TELEMETRY_PORT);
    Serial.printf("[NET]  TCP Telemetry/Cmd Port : %d\n", TCP_TELEMETRY_PORT);
}

// --- Command Handling -------------------------------------------------------
static void sendAck(const char *ackJson, IPAddress replyIp, uint16_t replyPort, bool viaTcp) {
    if (viaTcp && tcpClient && tcpClient.connected()) {
        tcpClient.print(ackJson);
    } else if (replyIp != IPAddress(0, 0, 0, 0)) {
        udp.beginPacket(replyIp, replyPort);
        udp.write((const uint8_t *)ackJson, strlen(ackJson));
        udp.endPacket();
    }
}

static void handleCommand(String cmd, IPAddress replyIp, uint16_t replyPort, bool viaTcp) {
    cmd.trim();
    if (cmd.length() == 0) return;

    char ackBuf[160];

    if (cmd.equalsIgnoreCase("HELLO") || cmd.equalsIgnoreCase("PING")) {
        if (!viaTcp) {
            registeredGsIp = replyIp;
            registeredGsPort = replyPort;
            lastGsHelloMs = millis();
        }
        snprintf(ackBuf, sizeof(ackBuf),
                 "{\"ack\":\"HELLO\",\"rate\":%d,\"qnh\":%.2f,\"ok\":%u}\n",
                 telemetryRateHz, seaLevelHpa, getSensorHealthMask());
        sendAck(ackBuf, replyIp, replyPort, viaTcp);
        return;
    }

    if (cmd.equalsIgnoreCase("TARE")) {
        if (bmpOk) {
            baseAltM = rawAltM;
            relAltM = 0.0f;
            prevRelAltM = 0.0f;
            vspeedMs = 0.0f;
        }
        snprintf(ackBuf, sizeof(ackBuf),
                 "{\"ack\":\"TARE\",\"base_alt\":%.2f,\"ok\":%s}\n",
                 safeFloat(baseAltM), bmpOk ? "true" : "false");
        sendAck(ackBuf, replyIp, replyPort, viaTcp);
        Serial.printf("[CMD]  TARE -> baseAlt=%.2f m\n", baseAltM);
        return;
    }

    if (cmd.equalsIgnoreCase("CALIB")) {
        bool calOk = imu.calibrate(IMU_CALIB_SAMPLES);
        snprintf(ackBuf, sizeof(ackBuf),
                 "{\"ack\":\"CALIB\",\"ok\":%s}\n",
                 calOk ? "true" : "false");
        sendAck(ackBuf, replyIp, replyPort, viaTcp);
        Serial.printf("[CMD]  CALIB -> %s\n", calOk ? "OK" : "FAILED");
        return;
    }

    if (cmd.startsWith("RATE:") || cmd.startsWith("rate:")) {
        int newRate = cmd.substring(5).toInt();
        if (newRate < MIN_TELEMETRY_HZ) newRate = MIN_TELEMETRY_HZ;
        if (newRate > MAX_TELEMETRY_HZ) newRate = MAX_TELEMETRY_HZ;
        telemetryRateHz = newRate;
        snprintf(ackBuf, sizeof(ackBuf),
                 "{\"ack\":\"RATE\",\"rate\":%d}\n", telemetryRateHz);
        sendAck(ackBuf, replyIp, replyPort, viaTcp);
        Serial.printf("[CMD]  RATE -> %d Hz\n", telemetryRateHz);
        return;
    }

    if (cmd.startsWith("QNH:") || cmd.startsWith("qnh:")) {
        float newQnh = cmd.substring(4).toFloat();
        if (newQnh >= 850.0f && newQnh <= 1100.0f) {
            seaLevelHpa = newQnh;
            if (bmpOk) {
                rawAltM = 44330.0f * (1.0f - powf(pressureHpa / seaLevelHpa, 0.1903f));
                relAltM = rawAltM - baseAltM;
            }
        }
        snprintf(ackBuf, sizeof(ackBuf),
                 "{\"ack\":\"QNH\",\"qnh\":%.2f}\n", seaLevelHpa);
        sendAck(ackBuf, replyIp, replyPort, viaTcp);
        Serial.printf("[CMD]  QNH -> %.2f hPa\n", seaLevelHpa);
        return;
    }
}

static void pollIncomingCommands() {
    // 1. Poll UDP commands
    int packetSize = udp.parsePacket();
    if (packetSize > 0) {
        char rxBuf[128];
        int len = udp.read(rxBuf, sizeof(rxBuf) - 1);
        if (len > 0) {
            rxBuf[len] = '\0';
            handleCommand(String(rxBuf), udp.remoteIP(), udp.remotePort(), false);
        }
    }

    // 2. Accept new TCP client (replace stale client if a new one connects)
    if (tcpServer.hasClient()) {
        if (tcpClient && tcpClient.connected()) {
            tcpClient.stop();
        }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
        tcpClient = tcpServer.accept();
#else
        tcpClient = tcpServer.available();
#endif
        tcpClient.setNoDelay(true);
        tcpCmdBuffer = "";
        Serial.printf("[TCP]  Ground Station connected from %s\n",
                      tcpClient.remoteIP().toString().c_str());
    }

    // 3. Poll incoming TCP newline-delimited commands
    if (tcpClient && tcpClient.connected()) {
        while (tcpClient.available()) {
            char c = (char)tcpClient.read();
            if (c == '\n') {
                handleCommand(tcpCmdBuffer, tcpClient.remoteIP(), tcpClient.remotePort(), true);
                tcpCmdBuffer = "";
            } else if (c != '\r' && tcpCmdBuffer.length() < 96) {
                tcpCmdBuffer += c;
            }
        }
    }
}

// --- Telemetry Transmission -------------------------------------------------
static void sendTelemetryPacket(unsigned long nowMs) {
    packetSeq++;

    char pkt[420];
    int len = snprintf(
        pkt, sizeof(pkt),
        "{\"seq\":%lu,\"ms\":%lu,"
        "\"bmp_t\":%.2f,\"pres\":%.2f,\"alt\":%.2f,\"agl\":%.2f,\"vs\":%.2f,"
        "\"dht_t\":%.1f,\"hum\":%.1f,"
        "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
        "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
        "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
        "\"g\":%.2f,\"imu_t\":%.2f,"
        "\"rssi\":%d,\"ok\":%u,\"rate\":%d}\n",
        (unsigned long)packetSeq,
        nowMs,
        safeFloat(bmpTempC),
        safeFloat(pressureHpa),
        safeFloat(rawAltM),
        safeFloat(relAltM),
        safeFloat(vspeedMs),
        safeFloat(dhtTempC),
        safeFloat(dhtHumidity),
        safeFloat(imu.ax),
        safeFloat(imu.ay),
        safeFloat(imu.az),
        safeFloat(imu.gx),
        safeFloat(imu.gy),
        safeFloat(imu.gz),
        safeFloat(imu.roll),
        safeFloat(imu.pitch),
        safeFloat(imu.yaw),
        safeFloat(imu.totalG),
        safeFloat(imu.tempC),
        getWifiRssi(),
        getSensorHealthMask(),
        telemetryRateHz
    );

    if (len <= 0 || len >= (int)sizeof(pkt)) {
        return;
    }

    // Transmit over UDP (unicast to registered GS, static GS, or subnet broadcast)
    bool gsRegistered = (registeredGsIp != IPAddress(0, 0, 0, 0)) &&
                        ((nowMs - lastGsHelloMs) < GS_REGISTER_TIMEOUT_MS);

    if (gsRegistered) {
        udp.beginPacket(registeredGsIp, registeredGsPort);
        udp.write((const uint8_t *)pkt, (size_t)len);
        udp.endPacket();
    } else if (hasStaticGsIp) {
        udp.beginPacket(staticGsIp, UDP_TELEMETRY_PORT);
        udp.write((const uint8_t *)pkt, (size_t)len);
        udp.endPacket();
    } else {
        udp.beginPacket(getBroadcastIp(), UDP_TELEMETRY_PORT);
        udp.write((const uint8_t *)pkt, (size_t)len);
        udp.endPacket();
    }

    // Transmit over TCP if a Ground Station client is connected
    if (tcpClient && tcpClient.connected()) {
        tcpClient.write((const uint8_t *)pkt, (size_t)len);
    }

#if SERIAL_ECHO_TELEMETRY
    Serial.print(pkt);
#endif
}

static void updateStatusLed(unsigned long nowMs) {
    // Slow steady blink (500 ms) when all sensors OK; fast blink (150 ms) on warning
    unsigned long interval = (getSensorHealthMask() == 0x07) ? 500 : 150;
    if (nowMs - lastLedToggleMs >= interval) {
        lastLedToggleMs = nowMs;
        ledState = !ledState;
        digitalWrite(STATUS_LED_PIN, ledState ? HIGH : LOW);
    }
}

// --- Arduino Setup & Main Loop ----------------------------------------------
void setup() {
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, HIGH);

    Serial.begin(SERIAL_BAUD);
    delay(400);
    Serial.println();
    Serial.println(F("============================================"));
    Serial.println(F("  ESP32 UAV TELEMETRY SYSTEM STARTING..."));
    Serial.println(F("============================================"));

    // Initialize shared I2C bus for BMP280 + MPU6050
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(I2C_CLOCK_HZ);
    Serial.printf("[I2C]  SDA=GPIO%d, SCL=GPIO%d @ %d Hz\n",
                  I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);

    // 1. BMP280
    if (initBmp280()) {
        Serial.printf("[BMP]  BMP280 OK at 0x%02X (baseAlt=%.2f m)\n", bmpAddr, baseAltM);
    } else {
        Serial.println(F("[BMP]  WARNING: BMP280 not found at 0x76 or 0x77! Will retry."));
    }

    // 2. DHT11
    dht.begin();
    Serial.printf("[DHT]  DHT11 configured on GPIO%d (sampling every %d ms)\n",
                  DHT_PIN, DHT_READ_INTERVAL_MS);

    // 3. MPU6050
    if (imu.begin(Wire)) {
        Serial.printf("[IMU]  MPU6050 OK at 0x%02X - calibrating (keep UAV level)...\n",
                      imu.address());
        if (imu.calibrate(IMU_CALIB_SAMPLES)) {
            Serial.println(F("[IMU]  Calibration complete."));
        } else {
            Serial.println(F("[IMU]  Calibration warning; using raw scale."));
        }
    } else {
        Serial.println(F("[IMU]  WARNING: MPU6050 not found at 0x68 or 0x69! Will retry."));
    }

    // 4. Wi-Fi & Sockets
    setupWiFi();

    Serial.println(F("[SYS]  Telemetry loop active."));
    digitalWrite(STATUS_LED_PIN, LOW);
}

void loop() {
    unsigned long nowMs = millis();

    // 1. High-rate IMU fusion (50 Hz)
    if (nowMs - lastImuUpdateMs >= IMU_LOOP_INTERVAL_MS) {
        lastImuUpdateMs = nowMs;
        imu.update(COMP_FILTER_ALPHA);
    }

    // 2. Barometer & DHT11 non-blocking updates
    sampleBmp280(nowMs);
    sampleDht11(nowMs);

    // 3. Process incoming Ground Station commands (UDP & TCP)
    pollIncomingCommands();

    // 4. Send Wi-Fi telemetry at configured rate
    unsigned long telemetryIntervalMs = (unsigned long)(1000 / telemetryRateHz);
    if (nowMs - lastTelemetryMs >= telemetryIntervalMs) {
        lastTelemetryMs = nowMs;
        sendTelemetryPacket(nowMs);
    }

    // 5. Periodic sensor health recovery & LED feedback
    attemptSensorRecovery(nowMs);
    updateStatusLed(nowMs);

    // 6. Periodic human-readable diagnostic summary on Serial Monitor (every 3 s)
    if (nowMs - lastStatusPrintMs >= 3000) {
        lastStatusPrintMs = nowMs;
        Serial.printf("[STAT] seq=%lu rate=%dHz ok=0x%X | AGL=%.2fm P=%.2fhPa T_bmp=%.1fC | "
                      "T_dht=%.1fC H=%.0f%% | R=%.1f P=%.1f G=%.2f | RSSI=%ddBm\n",
                      (unsigned long)packetSeq, telemetryRateHz, getSensorHealthMask(),
                      relAltM, pressureHpa, bmpTempC,
                      dhtTempC, dhtHumidity,
                      imu.roll, imu.pitch, imu.totalG, getWifiRssi());
    }
}
