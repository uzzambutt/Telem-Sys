#ifndef CUBESAT_PROTOCOL_H
#define CUBESAT_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

// ============================================================================
//  CUBESAT v2 ESP-NOW LONG-RANGE + 3x FEC TELEMETRY PROTOCOL
//  - No magnetometer (BMP280 + DHT11 + MPU6050 + Vibration + Bus Diagnostics)
//  - Every single 172-byte RF frame carries up to 3 consecutive telemetry
//    samples [seq-2, seq-1, seq] with CRC-16 validation!
//  - Up to 2 consecutive RF frame drops in mid-air are healed automatically
//    at the Ground Station ESP32 -> 0% effective telemetry loss!
//  - Operates on Espressif LR PHY locked to 250 kbps (+20 dBm, PS_NONE)
// ============================================================================

#define CSAT_MAGIC              0x43534154UL   // "CSAT"
#define CSAT_PKT_TELEMETRY_FEC  0x01
#define CSAT_PKT_COMMAND        0x02
#define CSAT_FEC_DEPTH          3              // 3 samples per RF packet (heals 2 consecutive drops)

// Sensor health bitmask (no magnetometer)
#define HEALTH_BMP280_BIT       0x01
#define HEALTH_DHT11_BIT        0x02
#define HEALTH_MPU6050_BIT      0x04

// Remote command opcodes (Ground ESP32 -> CubeSat ESP32 via ESP-NOW)
#define CMD_NONE                0
#define CMD_TARE_ALT            1              // Zero relative altitude (AGL = 0)
#define CMD_CALIB_IMU           2              // Re-zero MPU6050 3D pose & gyro bias
#define CMD_SET_RATE            3              // param = Hz (2..20)
#define CMD_SET_QNH             4              // param = QNH * 100 (e.g. 101325 = 1013.25 hPa)
#define CMD_SET_TX_POWER        5              // param = 0(MIN/8dBm), 1(LOW/14dBm), 2(HIGH/17dBm), 3(MAX/20dBm)
#define CMD_ALIGN_NOSE          6              // Auto-detect forward axis while nose pitched UP ~25-35 deg
#define CMD_SET_YAW_OFF         7              // param = deg*10, or 9999 to step +90 deg

// One compact high-precision telemetry sample (54 bytes)
struct __attribute__((packed)) CubeSatSample {
    uint32_t seq;              // Monotonic sample sequence number
    uint32_t uptimeMs;         // CubeSat ESP32 millis()
    uint8_t  sensorMask;       // HEALTH_* bitmask (bit0=BMP, bit1=DHT, bit2=MPU)
    uint8_t  flags;            // Reserved flags
    int32_t  pressurePa;       // BMP280 pressure in Pa (101325 = 1013.25 hPa)
    int32_t  altAslCm;         // Kalman-filtered ASL altitude in cm
    int32_t  altAglCm;         // Kalman-filtered AGL altitude in cm
    int16_t  vspeedCms;        // Kalman-filtered vertical speed in cm/s
    int16_t  bmpTempC100;      // BMP280 temperature in 0.01 C
    int16_t  dhtTempC10;       // DHT11 temperature in 0.1 C
    uint16_t dhtHumP10;        // DHT11 relative humidity in 0.1 %
    int16_t  axMg;             // Body Accel X in milli-g
    int16_t  ayMg;             // Body Accel Y in milli-g
    int16_t  azMg;             // Body Accel Z in milli-g
    int16_t  gx50;             // Body Gyro X * 50 (0.02 deg/s res)
    int16_t  gy50;             // Body Gyro Y * 50
    int16_t  gz50;             // Body Gyro Z * 50
    int16_t  rollCdeg;         // Roll in 0.01 deg
    int16_t  pitchCdeg;        // Pitch in 0.01 deg
    int16_t  yawCdeg;          // Relative Gyro Yaw in 0.01 deg
    uint16_t totalGMg;         // Total G-force magnitude in milli-g
    uint16_t vibRmsMg;         // High-pass RMS airframe vibration in milli-g
    int16_t  imuTempC100;      // MPU6050 die temperature in 0.01 C
};

// Redundant Sliding-Window FEC Frame (172 bytes <= 250-byte ESP-NOW limit)
struct __attribute__((packed)) CubeSatFecPacket {
    uint32_t      magic;                       // CSAT_MAGIC
    uint8_t       pktType;                     // CSAT_PKT_TELEMETRY_FEC
    uint8_t       sampleCount;                 // 1..CSAT_FEC_DEPTH (ordered oldest -> newest)
    uint8_t       rateHz;                      // Current CubeSat sample/TX rate
    uint8_t       txPowerLvl;                  // 0..3 (MIN/LOW/HIGH/MAX)
    CubeSatSample samples[CSAT_FEC_DEPTH];     // Sliding window [N-2, N-1, N]
    uint16_t      crc16;                       // CCITT CRC-16 over all preceding bytes
};

// Bidirectional Ground -> CubeSat Command Packet (14 bytes)
struct __attribute__((packed)) CubeSatCommandPacket {
    uint32_t magic;            // CSAT_MAGIC
    uint8_t  pktType;          // CSAT_PKT_COMMAND
    uint8_t  opcode;           // CMD_*
    uint16_t cmdId;            // Monotonic ID for burst deduplication
    int32_t  param;            // Optional command parameter
    uint16_t crc16;            // CCITT CRC-16
};

static_assert(sizeof(CubeSatSample) == 54, "CubeSatSample must be 54 bytes");
static_assert(sizeof(CubeSatFecPacket) == 172, "CubeSatFecPacket must be 172 bytes");
static_assert(sizeof(CubeSatFecPacket) <= 250, "Must fit inside single 250-byte ESP-NOW frame");
static_assert(sizeof(CubeSatCommandPacket) == 14, "CubeSatCommandPacket must be 14 bytes");

static inline uint16_t csatCrc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static inline int8_t csatPowerToQuarterDbm(uint8_t lvl) {
    switch (lvl) {
        case 0: return 32;  //  8.0 dBm (MIN)
        case 1: return 56;  // 14.0 dBm (LOW)
        case 2: return 68;  // 17.0 dBm (HIGH)
        case 3: return 80;  // 20.0 dBm (MAX)
        default: return 80;
    }
}

#endif // CUBESAT_PROTOCOL_H
