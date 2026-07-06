#pragma once
#include <stdint.h>
#include "flight_data.h"

/**
 * @file gps.h
 * @brief U-Blox NEO-M9N UBX parser and configuration.
 */

/** @brief Initialize UART and GPS receiver. @return true on success. */
bool gps_init();

/** @brief Poll UART and update shared GpsState (call from loop). */
void gps_ubx_task();

/** @brief Set navigation solution output rate in Hz. */
void gps_set_rate(uint8_t hz);

/** @brief Disable NMEA output to reduce UART traffic. */
void gps_disable_nmea_output();
