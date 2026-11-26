#ifndef UAV_TX_CONFIG_H
#define UAV_TX_CONFIG_H

// ============================================================================
//  ESP32 UAV TRANSMITTER (AIRBORNE NODE) - CONFIGURATION
//  Sensors: BMP280 + DHT11 + MPU6050 + GY-271 (QMC5883L / HMC5883L)
//  Radio  : NRF24L01+ PA+LNA (VSPI)
// ============================================================================

// --- NRF24L01+ PA+LNA RF Settings (MUST match ground_receiver/config.h!) ----
#define NRF_CE_PIN              17          // Chip Enable
#define NRF_CSN_PIN             5           // VSPI Chip Select (SS)
// VSPI hardware pins on ESP32 DevKit v1: SCK=GPIO18, MISO=GPIO19, MOSI=GPIO23

#define RF_PIPE_ADDRESS         "UAV01"     // 5-byte RF pipe address (exact match on RX)
#define RF_CHANNEL              108         // 2508 MHz (above Wi-Fi ch 1-11 for clean range)

// Default PA Level:
//   RF24_PA_MIN  (0) / RF24_PA_LOW  (1) -> Best for bench testing (< 2 m apart, avoids LNA saturation)
//   RF24_PA_HIGH (2) / RF24_PA_MAX  (3) -> Best for outdoor long-range flight (requires solid 3.3V supply + 100uF cap!)
// Can also be changed live from UAV_GroundStation.exe!
#define RF_DEFAULT_PA_LEVEL     RF24_PA_LOW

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
#define COMP_FILTER_ALPHA           0.96f       // Complementary filter gyro weight
#define MAG_CALIB_DURATION_MS       10000       // 10-second figure-8 calibration on MAGCAL cmd

// --- Sampling & RF Transmit Rates -------------------------------------------
#define DEFAULT_TELEMETRY_HZ    10          // Default RF frame-pair rate (1..25 Hz)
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
