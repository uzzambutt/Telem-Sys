#ifndef UAV_TELEMETRY_CONFIG_H
#define UAV_TELEMETRY_CONFIG_H

// ============================================================================
//  ESP32 UAV TELEMETRY SYSTEM - USER CONFIGURATION
// ============================================================================

// --- Wi-Fi Mode Selection ---------------------------------------------------
// true  = Access Point (AP) mode: ESP32 creates its own Wi-Fi hotspot.
//         Best for outdoor/field UAV flights (no router required).
//         Connect your laptop to AP_SSID and use IP 192.168.4.1 in the EXE.
// false = Station (STA) mode: ESP32 joins your existing Wi-Fi router/hotspot.
#define WIFI_AP_MODE            true

// Access Point (AP) Credentials (used when WIFI_AP_MODE == true)
#define AP_SSID                 "UAV_Telemetry_AP"
#define AP_PASSWORD             "uav12345"          // Must be >= 8 characters
#define AP_CHANNEL              6
#define AP_MAX_CLIENTS          4

// Station (STA) Credentials (used when WIFI_AP_MODE == false)
#define STA_SSID                "YOUR_WIFI_SSID"
#define STA_PASSWORD            "YOUR_WIFI_PASSWORD"
#define STA_CONNECT_TIMEOUT_MS  15000

// Network Telemetry Ports
#define UDP_TELEMETRY_PORT      4210                // Primary low-latency UDP stream & commands
#define TCP_TELEMETRY_PORT      4211                // Reliable TCP stream & commands

// Optional static Ground Station IP for STA mode (leave empty "" for auto-discovery)
#define GS_STATIC_IP            ""

// --- Sensor Pin Definitions (ESP32 DevKit v1 / ESP32-WROOM-32) --------------
#define I2C_SDA_PIN             21                  // Shared by BMP280 and MPU6050
#define I2C_SCL_PIN             22                  // Shared by BMP280 and MPU6050
#define I2C_CLOCK_HZ            400000              // 400 kHz Fast-Mode I2C

#define DHT_PIN                 4                   // DHT11 Data Pin (use 10k pull-up if bare sensor)
#define DHT_TYPE                DHT11

#define STATUS_LED_PIN          2                   // Onboard LED on most ESP32 DevKit boards

// --- Barometer & IMU Calibration Defaults -----------------------------------
#define DEFAULT_SEA_LEVEL_HPA   1013.25f            // Local QNH pressure in hPa
#define IMU_CALIB_SAMPLES       250                 // Startup calibration samples (~0.5 s)
#define COMP_FILTER_ALPHA       0.96f               // Complementary filter gyro weight

// --- Sampling & Transmission Rates ------------------------------------------
#define DEFAULT_TELEMETRY_HZ    10                  // Default Wi-Fi packet rate (1..25 Hz)
#define MIN_TELEMETRY_HZ        1
#define MAX_TELEMETRY_HZ        25
#define IMU_LOOP_INTERVAL_MS    20                  // 50 Hz internal IMU fusion loop
#define BMP_READ_INTERVAL_MS    50                  // 20 Hz barometer sampling
#define DHT_READ_INTERVAL_MS    2000                // 0.5 Hz DHT11 sampling (hardware minimum)
#define DHT_STALE_TIMEOUT_MS    10000               // Mark DHT unhealthy after 10 s without valid read
#define GS_REGISTER_TIMEOUT_MS  12000               // Fallback to broadcast if no HELLO for 12 s

// --- Serial Debugging -------------------------------------------------------
#define SERIAL_BAUD             115200
#define SERIAL_ECHO_TELEMETRY   false               // Set true to also print JSON packets to Serial

#endif // UAV_TELEMETRY_CONFIG_H
