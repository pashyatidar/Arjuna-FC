#pragma once
#include "flight_data.h"

/**
 * @file state_machine.h
 * @brief Flight-phase FSM with EEPROM crash recovery.
 */

/** @brief EEPROM magic value ("ARJ1") for valid recovery data. */
const uint32_t RECOVERY_MAGIC = 0x41524A31;

/** @brief Persisted FSM state for brown-out recovery. */
struct RecoveryData {
    uint32_t magic;
    FlightState state;
    float max_altitude;
};

/** @brief Initialize FSM and attempt EEPROM recovery. */
void state_machine_init();

/** @brief Evaluate transitions and update state from telemetry. */
void state_machine_update(RocketState* state);

/** @brief Return current flight phase. */
FlightState get_current_state();

/** @brief Human-readable state name for logging. */
const char* get_state_name(FlightState state);

/** @brief Wake peripherals from standby low-power mode. */
void exit_standby_low_power();

/** @brief Enter standby low-power mode. */
void enter_standby_low_power();

/** @brief Persist current FSM state to EEPROM. */
void save_state_recovery();

/** @brief Invalidate EEPROM recovery data. */
void clear_state_recovery();
