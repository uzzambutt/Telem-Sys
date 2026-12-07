#ifndef CUBESAT_TX_CONFIG_H
#define CUBESAT_TX_CONFIG_H

// ============================================================================
//  CUBESAT v2 AIRBORNE TRANSMITTER - CONFIGURATION
//  Sensors: BMP280 (Kalman Altimeter) + DHT11 + MPU6050 (100 Hz 3D IMU)
//  Radio  : ESP-NOW Long Range locked to 250 kbps PHY + 3x Sliding-Window FEC
// ============================================================================

// --- ESP-NOW Long-Range Radio (MUST match ground_rx/config.h!) --------------
#define ESPNOW_CHANNEL              1       // Channel 1 (2412 MHz) - clean non-overlapping band
#define ESPNOW_LONG_RANGE_250K      true    // Locks LR PHY @ 250 kbps for maximum sensitivity & range
#define DEFAULT_TX_POWER_LVL        3       // 0=MIN(8dBm), 1=LOW(14dBm), 2=HIGH(17dBm), 3=MAX(20dBm)

// --- Shared I2C Bus (BMP280 + MPU6050) --------------------------------------
#define I2C_SDA_PIN                 21
#define I2C_SCL_PIN                 22
// 100 kHz I2C is rock-solid on battery rails and long wires (change to 400000 if desired)
#define I2C_CLOCK_HZ                100000

// --- DHT11 Digital Pin ------------------------------------------------------
#define DHT_PIN                     4       // Add 10k pull-up to 3.3V if bare 4-pin DHT11
#define DHT_TYPE                    DHT11

// --- Status LED -------------------------------------------------------------
#define STATUS_LED_PIN              2

// --- Calibration & Filtering ------------------------------------------------
#define DEFAULT_SEA_LEVEL_HPA       1013.25f
#define IMU_CALIB_SAMPLES           250     // ~0.5 s startup 3D gravity + gyro bias lock
#define IMU_DEFAULT_YAW_OFFSET_DEG  0.0f    // Overridden by saved Set Nose / Rot 90 in NVS flash
#define COMP_FILTER_ALPHA           0.97f   // Smooth 100 Hz gyro-dominant complementary weight

// --- High-Smoothness Sampling & Telemetry Rates -----------------------------
#define DEFAULT_TELEMETRY_HZ        15      // Default 15 Hz (3x FEC recovers up to 2 lost frames!)
#define MIN_TELEMETRY_HZ            2
#define MAX_TELEMETRY_HZ            20
#define IMU_LOOP_INTERVAL_MS        10      // 100 Hz internal IMU fusion for silky attitude tracking
#define BMP_READ_INTERVAL_MS        40      // 25 Hz barometer feeding 1D Kalman altitude/vspeed filter
#define DHT_READ_INTERVAL_MS        2000    // 0.5 Hz non-blocking DHT11 poll
#define DHT_STALE_TIMEOUT_MS        10000

#define SERIAL_BAUD                 115200

#endif // CUBESAT_TX_CONFIG_H
