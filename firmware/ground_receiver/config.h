#ifndef GROUND_RX_CONFIG_H
#define GROUND_RX_CONFIG_H

// ============================================================================
//  ESP32 GROUND STATION RECEIVER (USB BRIDGE TO PC) - CONFIGURATION
//  Radio : NRF24L01+ PA+LNA (VSPI)
//  PC Link: USB Serial COM Port @ 115200 baud -> UAV_GroundStation.exe
// ============================================================================

// --- NRF24L01+ PA+LNA RF Settings (MUST match uav_transmitter/config.h!) ----
#define NRF_CE_PIN              17          // Chip Enable
#define NRF_CSN_PIN             5           // VSPI Chip Select (SS)
// VSPI hardware pins on ESP32 DevKit v1: SCK=GPIO18, MISO=GPIO19, MOSI=GPIO23

#define RF_PIPE_ADDRESS         "UAV01"     // 5-byte RF pipe address (exact match on TX)
#define RF_CHANNEL              108         // 2508 MHz (above Wi-Fi ch 1-11)

// Ground RX also transmits hardware ACK Payloads back to the UAV:
// Use RF24_PA_LOW for close bench testing, RF24_PA_HIGH/MAX outdoors.
#define RF_DEFAULT_PA_LEVEL     RF24_PA_LOW

// --- Status LED -------------------------------------------------------------
#define STATUS_LED_PIN          2           // Blinks on every received RF packet pair

// --- USB Serial Link to UAV_GroundStation.exe -------------------------------
#define PC_SERIAL_BAUD          115200
#define LQI_WINDOW_PACKETS      20          // Rolling window for Link Quality % calculation

#endif // GROUND_RX_CONFIG_H
