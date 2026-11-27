#ifndef GROUND_RX_CONFIG_H
#define GROUND_RX_CONFIG_H

// ============================================================================
//  ESP32 GROUND STATION RECEIVER (USB BRIDGE TO PC) - ESP-NOW CONFIGURATION
//  Radio  : Built-in ESP32 ESP-NOW Long Range (no external radio wiring needed!)
//  PC Link: USB Serial COM Port @ 115200 baud -> UAV_GroundStation.exe
// ============================================================================

// --- ESP-NOW Radio Settings (MUST match uav_transmitter/config.h!) ----------
#define ESPNOW_CHANNEL          6           // Fixed Wi-Fi channel (1..11)
#define ESPNOW_LONG_RANGE_MODE  true        // true = Espressif LR PHY (up to ~1 km LOS)
#define DEFAULT_TX_POWER_LVL    3           // 0=MIN(8dBm), 1=LOW(14dBm), 2=HIGH(17dBm), 3=MAX(20dBm)

// --- Status LED -------------------------------------------------------------
#define STATUS_LED_PIN          2           // Blinks on every received ESP-NOW telemetry packet

// --- USB Serial Link to UAV_GroundStation.exe -------------------------------
#define PC_SERIAL_BAUD          115200
#define LQI_WINDOW_PACKETS      20          // Rolling window for Link Quality % calculation

#endif // GROUND_RX_CONFIG_H
