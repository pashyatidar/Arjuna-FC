#pragma once
#include "flight_data.h"

/**
 * @file sd_logger.h
 * @brief Binary SD card flight data logger.
 */

/** @brief Mount SD card and open log file. @return true on success. */
bool sd_logger_init();

/** @brief Append one RocketState record to the log file. */
void sd_log_data(RocketState* state);

/** @brief Write a text event marker to the log file. */
void sd_log_event(const char* msg);
