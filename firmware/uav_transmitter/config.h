#ifndef UAV_TX_CONFIG_H
#define UAV_TX_CONFIG_H

// ============================================================================
//  ESP32 UAV TRANSMITTER (AIRBORNE NODE) - ESP-NOW CONFIGURATION
//  Sensors: BMP280 + DHT11 + MPU6050 + GY-271 (QMC5883L / HMC5883L)
//  Radio  : Built-in ESP32 ESP-NOW Long Range (2.4 GHz, Zero-Config Broadcast)
// ============================================================================

// --- ESP-NOW Radio Settings (MUST match ground_receiver/config.h!) ----------
#define ESPNOW_CHANNEL          6           // Fixed Wi-Fi channel (1..11)
#define ESPNOW_LONG_RANGE_MODE  true        // true = Espressif LR PHY (up to ~1 km LOS)
#define DEFAULT_TX_POWER_LVL    3           // 0=MIN(8dBm), 1=LOW(14dBm), 2=HIGH(17dBm), 3=MAX(20dBm)

// --- Shared I2C Bus (BMP280 + MPU6050 + GY-271) -----------------------------
#define I2C_SDA_PIN             21
#define I2C_SCL_PIN             22
#define I2C_CLOCK_HZ            400000      // 400 kHz Fast-Mode I2C

// --- DHT11 Digital Pin ------------------------------------------------------
#define DHT_PIN                 4           // Add 10k pull-up to 3.3V if bare 4-pin DHT11
#define DHT_TYPE                DHT11

// --- Status LED -------------------------------------------------------------
#define STATUS_LED_PIN          2           // Onboard LED on ESP32 DevKit v1

// --- Sensor Calibration & Declination ---------------------------------------
#define DEFAULT_SEA_LEVEL_HPA       1013.25f    // Local QNH barometric reference (hPa)
#define MAGNETIC_DECLINATION_DEG    0.0f        // Local magnetic declination (+East, -West)
#define IMU_CALIB_SAMPLES           250         // Startup gyro/level calibration (~0.5 s)
#define IMU_DEFAULT_YAW_OFFSET_DEG  0.0f        // Default horizontal mounting rotation (0, 90, -90, 180; overridden by saved Set Nose / Rot 90 in flash)
#define COMP_FILTER_ALPHA           0.96f       // Complementary filter gyro weight
#define MAG_CALIB_DURATION_MS       10000       // 10-second figure-8 calibration on MAGCAL cmd

// --- Sampling & ESP-NOW Transmit Rates --------------------------------------
#define DEFAULT_TELEMETRY_HZ    10          // Default packet rate (1..25 Hz)
#define MIN_TELEMETRY_HZ        1
#define MAX_TELEMETRY_HZ        25
#define IMU_LOOP_INTERVAL_MS    20          // 50 Hz internal IMU fusion
#define MAG_READ_INTERVAL_MS    25          // 40 Hz GY-271 magnetometer sampling
#define BMP_READ_INTERVAL_MS    50          // 20 Hz BMP280 barometer sampling
#define DHT_READ_INTERVAL_MS    2000        // 0.5 Hz DHT11 sampling (hardware minimum)
#define DHT_STALE_TIMEOUT_MS    10000       // Mark DHT unhealthy after 10 s without valid read

// --- USB Serial Debug -------------------------------------------------------
#define SERIAL_BAUD             115200

#endif // UAV_TX_CONFIG_H
