#ifndef ESPNOW_PROTOCOL_H
#define ESPNOW_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

// ============================================================================
//  SHARED ESP-NOW LONG-RANGE TELEMETRY PROTOCOL (v3)
//  - Single atomic 110-byte binary telemetry packet (ESP-NOW max = 250 bytes)
//  - Zero MAC configuration needed (broadcast + magic + CRC-16 validation)
//  - Full IEEE-754 float precision for BMP280, DHT11, MPU6050, GY-271
//  - Bidirectional 14-byte command packets (TARE, CALIB, MAGCAL, RATE, QNH, PA)
// ============================================================================

#define ESPNOW_MAGIC            0x55415632UL   // "UAV2"
#define PKT_TYPE_TELEMETRY      0x01
#define PKT_TYPE_COMMAND        0x02

// Sensor health bitmask
#define HEALTH_BMP280_BIT       0x01
#define HEALTH_DHT11_BIT        0x02
#define HEALTH_MPU6050_BIT      0x04
#define HEALTH_GY271_BIT        0x08
#define HEALTH_GY271_IS_QMC     0x10           // 1 = QMC5883L (0x0D), 0 = HMC5883L (0x1E)
#define HEALTH_MAGCAL_ACTIVE    0x20           // 1 = 10-second figure-8 mag calibration running

// Remote command opcodes (Ground ESP32 -> UAV ESP32 via ESP-NOW)
#define CMD_NONE                0
#define CMD_TARE_ALT            1              // Zero relative altitude (AGL = 0)
#define CMD_CALIB_IMU           2              // Re-zero MPU6050 gyro & level biases
#define CMD_CALIB_MAG           3              // Start 10-second GY-271 figure-8 calibration
#define CMD_SET_RATE            4              // param = Hz (1..25)
#define CMD_SET_QNH             5              // param = QNH * 100 (e.g. 101325 = 1013.25 hPa)
#define CMD_SET_TX_POWER        6              // param = 0(MIN/8dBm), 1(LOW/14dBm), 2(HIGH/17dBm), 3(MAX/20dBm)
#define CMD_ALIGN_NOSE          7              // Auto-detect forward nose axis while UAV nose is pitched up ~25-35 deg
#define CMD_SET_YAW_OFF         8              // param = deg*10 (0..3599), or 9999 to step +90 deg

struct __attribute__((packed)) EspNowTelemetryPacket {
    uint32_t magic;            // ESPNOW_MAGIC
    uint8_t  pktType;          // PKT_TYPE_TELEMETRY
    uint8_t  sensorMask;       // HEALTH_* bitmask
    uint8_t  rateHz;           // Current TX rate (1..25 Hz)
    uint8_t  txPowerLvl;       // 0..3 (MIN/LOW/HIGH/MAX)
    uint32_t seq;              // Monotonic sequence counter
    uint32_t uptimeMs;         // UAV millis()

    // BMP280
    float    bmpTempC;
    float    pressureHpa;
    float    altAslM;
    float    altAglM;
    float    vspeedMs;

    // DHT11
    float    dhtTempC;
    float    dhtHumidity;

    // MPU6050
    float    ax;
    float    ay;
    float    az;
    float    gx;
    float    gy;
    float    gz;
    float    roll;
    float    pitch;
    float    yaw;
    float    totalG;
    float    imuTempC;

    // GY-271 Magnetometer
    float    mx;
    float    my;
    float    mz;
    float    magFieldUt;
    float    headingDeg;

    uint16_t crc16;            // CRC-16/CCITT over preceding bytes
};

struct __attribute__((packed)) EspNowCommandPacket {
    uint32_t magic;            // ESPNOW_MAGIC
    uint8_t  pktType;          // PKT_TYPE_COMMAND
    uint8_t  opcode;           // CMD_*
    uint16_t cmdId;            // Monotonic ID for deduplication
    int32_t  param;            // Optional command parameter
    uint16_t crc16;            // CRC-16/CCITT over preceding bytes
};

static_assert(sizeof(EspNowTelemetryPacket) <= 250, "Telemetry packet must fit in single 250-byte ESP-NOW frame");
static_assert(sizeof(EspNowCommandPacket) <= 250, "Command packet must fit in single 250-byte ESP-NOW frame");

static inline uint16_t calcCrc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

// Maps PA level 0..3 -> ESP32 Wi-Fi TX power in 0.25 dBm steps (range 8..80 = 2..20 dBm)
static inline int8_t txPowerLevelToQuarterDbm(uint8_t lvl) {
    switch (lvl) {
        case 0: return 32;  //  8.0 dBm (MIN)
        case 1: return 56;  // 14.0 dBm (LOW)
        case 2: return 68;  // 17.0 dBm (HIGH)
        case 3: return 80;  // 20.0 dBm (MAX)
        default: return 80;
    }
}

#endif // ESPNOW_PROTOCOL_H
