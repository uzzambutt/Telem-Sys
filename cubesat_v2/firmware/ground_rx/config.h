#ifndef CUBESAT_GROUND_RX_CONFIG_H
#define CUBESAT_GROUND_RX_CONFIG_H

// ============================================================================
//  CUBESAT v2 GROUND STATION RECEIVER (USB BRIDGE TO PC) - CONFIGURATION
//  Radio  : Built-in ESP32 ESP-NOW LR-250K + 3x FEC Auto-Healing Receiver
//  PC Link: USB Serial COM Port @ 115200 baud -> CubeSat_GroundStation.exe
// ============================================================================

// --- ESP-NOW Long-Range Radio (MUST match cubesat_tx/config.h!) -------------
#define ESPNOW_CHANNEL              1       // Channel 1 (2412 MHz)
#define ESPNOW_LONG_RANGE_250K      true    // Locks LR PHY @ 250 kbps for maximum range
#define DEFAULT_TX_POWER_LVL        3       // 3 = MAX (+20 dBm) for long-range command uplink

// --- Status LED & Serial ----------------------------------------------------
#define STATUS_LED_PIN              2
#define PC_SERIAL_BAUD              115200
#define LQI_WINDOW_PACKETS          30      // Rolling window for raw RF LQI %

#endif // CUBESAT_GROUND_RX_CONFIG_H
