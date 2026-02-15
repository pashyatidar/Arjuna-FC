#pragma once
#include "pico/stdlib.h"

// =========================================================
// DEBUG MODE (Comment out for flight mode)
// =========================================================
#define DEBUG_MODE  // Enables Serial printing

// =========================================================
// RP2350 PINOUT CONFIGURATION
// =========================================================

// I2C0: LSM9DS1 IMU (9-DOF)
#define I2C0_SDA_PIN        20
#define I2C0_SCL_PIN        21
#define I2C0_FREQ_HZ        400000
#define LSM9DS1_I2C_ADDR    0x6A 

// SPI0: DPS310 BAROMETER
#define SPI0_MISO_PIN       16
#define SPI0_MOSI_PIN       19
#define SPI0_SCK_PIN        18
#define SPI0_CS_PIN         17

// SPI1: SD CARD
#define SD_MISO_PIN         8
#define SD_MOSI_PIN         11
#define SD_SCK_PIN          10
#define SD_CS_PIN           9

// UART0: U-BLOX NEO-M9N GPS (UBX Binary @ 115200)
#define UART0_TX_PIN        0
#define UART0_RX_PIN        1
#define UART0_BAUD          115200 

// UART1: RYLR993 LORA TELEMETRY
// Note: RYLR993 connects via UART. ensure module is configured 
// to match this baud rate using AT+IPR=115200
#define UART1_TX_PIN        4
#define UART1_RX_PIN        5
#define UART1_BAUD          9600 

// ADC: WURTH DIFFERENTIAL PRESSURE
#define ADC_DIFFPRESS_PIN   26  // GPIO 26 (ADC0)
#define ADC_CHANNEL_PDUS    0

// PYRO CHANNELS
#define PYRO_DROGUE_PIN     14
#define PYRO_MAIN_PIN       15

// =========================================================
// SENSOR CALIBRATION
// =========================================================
#define MPX_OFFSET_V    0.2f       
#define MPX_SCALE_FACTOR 22222.22f

// =========================================================
// TIMING
// =========================================================
#define SENSOR_ISR_FREQ_HZ  150
#define TELEMETRY_RATE_HZ   10

// =========================================================
// BUFFER SIZES
// =========================================================
#define SD_BUFFER_SIZE      128  // Packets

// =========================================================
// FLIGHT PARAMETERS
// =========================================================
#define SEA_LEVEL_PRESSURE  101325.0f
#define MAIN_DEPLOY_ALT_M   457.0f

// =========================================================
// CONTINUITY CHECK SETTINGS
// =========================================================
#define CONT_DROGUE_ENABLE_PIN 19
#define CONT_MAIN_ENABLE_PIN   20
#define CONT_DROGUE_ADC_PIN_GPIO 40  // ADC1
#define CONT_MAIN_ADC_PIN_GPIO   41  // ADC2

// ADC Channels for RP2040 (GPIO 26=0, 27=1, 28=2)
#define ADC_CHAN_DROGUE     0
#define ADC_CHAN_MAIN       1

// Threshold from your reference code (Adjust if 12-bit vs 10-bit)
// Reference used analogReadResolution(12) -> 0..4095. Threshold 300.
#define CONT_THRESHOLD      300

// =========================================================
// DEBUG MACROS
// =========================================================
#ifdef DEBUG_MODE
  #define DEBUG_PRINT(x)       Serial.print(x)
  #define DEBUG_PRINTLN(x)     Serial.println(x)
  #define DEBUG_PRINTF(...)    Serial.printf(__VA_ARGS__)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  #define DEBUG_PRINTF(...)
#endif