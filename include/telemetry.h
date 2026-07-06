#pragma once
#include <stdint.h>
#include "flight_data.h"

/**
 * @file telemetry.h
 * @brief RYLR993 LoRa downlink telemetry.
 */

/** @brief Initialize LoRa module. @return true on success. */
bool telemetry_init();

/** @brief Transmit packed RocketState over LoRa. */
void telemetry_task(RocketState* state);

/** @brief Put LoRa module in low-power sleep mode. */
void telemetry_set_sleep();

/** @brief Restore LoRa module to normal operating mode. */
void telemetry_set_normal();
