#pragma once
#include "pico/stdlib.h"

/**
 * @file config.h
 * @brief Pin map, peripheral settings, calibration constants, and debug macros.
 */

#define DEBUG_MODE

#define I2C0_SDA_PIN        0
#define I2C0_SCL_PIN        1
#define I2C0_FREQ_HZ        400000
#define LSM9DS1_I2C_ADDR    0x6A

#define SPI0_MISO_PIN       24
#define SPI0_MOSI_PIN       27
#define SPI0_SCK_PIN        26
#define SPI0_CS_PIN         25

#define SD_MISO_PIN         32
#define SD_MOSI_PIN         35
#define SD_SCK_PIN          34
#define SD_CS_PIN           33

#define UART0_TX_PIN        9
#define UART0_RX_PIN        8
#define UART0_BAUD          115200

#define UART1_TX_PIN        28
#define UART1_RX_PIN        29
#define UART1_BAUD          9600

#define ADC_DIFFPRESS_PIN   26
#define ADC_CHANNEL_PDUS    0

#define PYRO_DROGUE_PIN     4
#define PYRO_MAIN_PIN       5

#define MPX_OFFSET_V        0.2f
#define MPX_SCALE_FACTOR    22222.22f

#define SENSOR_ISR_FREQ_HZ  150
#define TELEMETRY_RATE_HZ   10

#define SD_BUFFER_SIZE      128

#define SEA_LEVEL_PRESSURE  101325.0f
#define MAIN_DEPLOY_ALT_M   457.0f

#define CONT_DROGUE_ENABLE_PIN   19
#define CONT_MAIN_ENABLE_PIN     20
#define CONT_DROGUE_ADC_PIN_GPIO 40
#define CONT_MAIN_ADC_PIN_GPIO   41

#define ADC_CHAN_DROGUE     0
#define ADC_CHAN_MAIN       1

#define CONT_THRESHOLD      300

#ifdef DEBUG_MODE
  #define DEBUG_PRINT(x)       Serial.print(x)
  #define DEBUG_PRINTLN(x)     Serial.println(x)
  #define DEBUG_PRINTF(...)    Serial.printf(__VA_ARGS__)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  #define DEBUG_PRINTF(...)
#endif
