#ifndef RF_PROTOCOL_H
#define RF_PROTOCOL_H

#include <stdint.h>

// ============================================================================
//  SHARED NRF24L01+ PA+LNA BINARY TELEMETRY PROTOCOL (v2)
//  - Uses 32-byte hardware-CRC16 frames (Frame A + Frame B per telemetry tick)
//  - Uses 8-byte ACK Payloads for zero-latency Ground -> UAV commands
//  - Operates on Channel 108 (2508 MHz, above Wi-Fi channels 1-11) @ 250 kbps
// ============================================================================

#define RF_PROTOCOL_VERSION     2
#define RF_FRAME_TYPE_A         0xA1
#define RF_FRAME_TYPE_B         0xA2
#define RF_CMD_MAGIC            0xC5

// Sensor health bitmask (RfFrameA.sensorMask)
#define HEALTH_BMP280_BIT       0x01
#define HEALTH_DHT11_BIT        0x02
#define HEALTH_MPU6050_BIT      0x04
#define HEALTH_GY271_BIT        0x08
#define HEALTH_GY271_IS_QMC     0x10   // 1 = QMC5883L (0x0D), 0 = HMC5883L (0x1E)
#define HEALTH_MAGCAL_ACTIVE    0x20   // 1 = 10-second figure-8 mag calibration running

// Remote command opcodes (Ground ESP32 -> UAV ESP32 via NRF24 ACK Payload)
#define CMD_NONE                0
#define CMD_TARE_ALT            1      // Zero relative altitude (AGL = 0)
#define CMD_CALIB_IMU           2      // Re-zero MPU6050 gyro & level biases
#define CMD_CALIB_MAG           3      // Start 10-second GY-271 hard-iron calibration
#define CMD_SET_RATE            4      // param = Hz (1..25)
#define CMD_SET_QNH             5      // param = QNH * 100 (e.g. 101325 = 1013.25 hPa)
#define CMD_SET_PA_LEVEL        6      // param = 0(MIN), 1(LOW), 2(HIGH), 3(MAX)

// Frame A (32 bytes): Barometer, Attitude, GY-271 Heading, System Health
struct __attribute__((packed)) RfFrameA {
    uint8_t  frameType;        // 0xA1
    uint8_t  sensorMask;       // HEALTH_* bitmask
    uint16_t seq;              // Packet sequence number (shared with Frame B)
    uint32_t uptimeMs;         // UAV ESP32 millis()
    int32_t  pressurePa;       // BMP280 pressure in Pascals (e.g. 101325 = 1013.25 hPa)
    int32_t  altAslCm;         // BMP280 altitude ASL in cm
    int32_t  altAglCm;         // BMP280 relative altitude AGL in cm
    int16_t  vspeedCms;        // Vertical speed in cm/s
    int16_t  rollCdeg;         // Roll in 0.01 deg (-18000..18000)
    int16_t  pitchCdeg;        // Pitch in 0.01 deg (-9000..9000)
    int16_t  yawCdeg;          // Gyro relative yaw in 0.01 deg (-18000..18000)
    uint16_t headingCdeg;      // GY-271 tilt-compensated heading in 0.01 deg (0..35999)
    uint8_t  rateHz;           // Active telemetry rate (1..25 Hz)
    uint8_t  txPowerLvl;       // Active NRF24 PA level (0..3)
};

// Frame B (32 bytes): Raw MPU6050 IMU, GY-271 Mag XYZ, BMP/DHT/IMU Climate
struct __attribute__((packed)) RfFrameB {
    uint8_t  frameType;        // 0xA2
    uint8_t  protocolVer;      // RF_PROTOCOL_VERSION (2)
    uint16_t seq;              // Matches RfFrameA.seq
    int16_t  axMg;             // Accel X in milli-g (1000 = 1.000 g)
    int16_t  ayMg;             // Accel Y in milli-g
    int16_t  azMg;             // Accel Z in milli-g
    int16_t  gxScaled;         // Gyro X * 50 (0.02 deg/s resolution, +/-655 deg/s)
    int16_t  gyScaled;         // Gyro Y * 50
    int16_t  gzScaled;         // Gyro Z * 50
    int16_t  magX_dUt;         // GY-271 Mag X in 0.1 uT
    int16_t  magY_dUt;         // GY-271 Mag Y in 0.1 uT
    int16_t  magZ_dUt;         // GY-271 Mag Z in 0.1 uT
    int16_t  bmpTempC100;      // BMP280 temp in 0.01 C
    int16_t  dhtTempC10;       // DHT11 temp in 0.1 C
    uint16_t dhtHumP10;        // DHT11 humidity in 0.1 %
    int16_t  imuTempC100;      // MPU6050 die temp in 0.01 C
    uint16_t totalGMg;         // Total G-force magnitude in milli-g
};

// Reverse Command Packet (8 bytes): Piggybacked via NRF24 ACK Payload
struct __attribute__((packed)) RfCommand {
    uint8_t  magic;            // RF_CMD_MAGIC (0xC5)
    uint8_t  opcode;           // CMD_*
    uint16_t cmdId;            // Monotonic command ID to deduplicate retries
    int32_t  param;            // Optional command parameter
};

static_assert(sizeof(RfFrameA) == 32, "RfFrameA must be exactly 32 bytes for NRF24L01+");
static_assert(sizeof(RfFrameB) == 32, "RfFrameB must be exactly 32 bytes for NRF24L01+");
static_assert(sizeof(RfCommand) == 8,  "RfCommand must be 8 bytes");

#endif // RF_PROTOCOL_H
