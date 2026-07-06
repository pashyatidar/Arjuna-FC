/**
 * @file state_machine.cpp
 * @brief Flight-phase FSM transitions, pyro firing, and EEPROM recovery.
 */

#include "state_machine.h"
#include "config.h"
#include "sd_logger.h"
#include "telemetry.h"
#include "sensors.h"
#include "gps.h"
#include "physics_utils.h"
#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>

static FlightState current_state = STATE_STANDBY;
static uint32_t event_counter = 0;

static float last_altitude = 0.0f;
static float last_pressure = 0.0f;

const uint32_t THRESH_BOOST      = 5;
const uint32_t THRESH_MACH_HIGH  = 5;
const uint32_t THRESH_MACH_LOW   = 10;
const uint32_t THRESH_MACH_MID   = 10;
const uint32_t THRESH_APOGEE     = 10;
const uint32_t THRESH_MAIN       = 5;
const uint32_t THRESH_LANDING    = 20;

void save_state_recovery() {
    RecoveryData data;
    data.magic = RECOVERY_MAGIC;
    data.state = current_state;
    data.max_altitude = last_altitude;

    EEPROM.put(0, data);
    EEPROM.commit();
}

void clear_state_recovery() {
    RecoveryData data;
    data.magic = 0;
    data.state = STATE_STANDBY;
    data.max_altitude = 0.0f;

    EEPROM.put(0, data);
    EEPROM.commit();
}

void attempt_recovery() {
    RecoveryData data;
    EEPROM.get(0, data);

    if (data.magic == RECOVERY_MAGIC) {
        if (data.state != STATE_STANDBY && data.state != STATE_RECOVERY) {
            current_state = data.state;
            sd_log_event("SYS_RECOVERED");

            if (current_state >= STATE_BOOST) {
                exit_standby_low_power();
            }
        }
    }
}

void state_machine_init() {
    pinMode(PYRO_DROGUE_PIN, OUTPUT);
    pinMode(PYRO_MAIN_PIN, OUTPUT);
    digitalWrite(PYRO_DROGUE_PIN, LOW);
    digitalWrite(PYRO_MAIN_PIN, LOW);

    EEPROM.begin(512);

    current_state = STATE_STANDBY;
    event_counter = 0;
    last_altitude = 0.0f;
    last_pressure = 101325.0f;

    attempt_recovery();
}

void fire_pyro(int pin, const char* name) {
    digitalWrite(pin, HIGH);
    sd_log_event(name);
}

void enter_standby_low_power() { telemetry_set_sleep(); }
void exit_standby_low_power() { telemetry_set_normal(); }

void change_state(FlightState new_state, const char* log_msg) {
    current_state = new_state;
    event_counter = 0;
    if (log_msg) sd_log_event(log_msg);
    save_state_recovery();
}

void state_machine_update(RocketState* state) {
    float current_acc = state->acc_z_earth_frame;
    float current_mach = state->mach_number;
    float current_alt = state->altitude;
    float current_pres = state->pressure_pa;

    switch (current_state) {

        case STATE_STANDBY:
            if (current_acc > (2.0f * Physics::G_EARTH)) {
                event_counter++;
            } else {
                event_counter = 0;
            }

            if (event_counter >= THRESH_BOOST) {
                current_state = STATE_BOOST;
                event_counter = 0;
                exit_standby_low_power();
                sd_log_event("LAUNCH");
            }
            break;

        case STATE_BOOST:
            if (current_acc < 0.0f) {
                event_counter++;
            } else {
                event_counter = 0;
            }

            if (event_counter >= THRESH_MACH_HIGH) {
                current_state = STATE_COAST_HIGH_MACH;
                event_counter = 0;
                sd_log_event("MECO");
            }
            break;

        case STATE_COAST_HIGH_MACH:
            if (current_mach < 0.7f) {
                event_counter++;
            } else {
                event_counter = 0;
            }

            if (event_counter >= THRESH_MACH_MID) {
                current_state = STATE_COAST_MID_MACH;
                event_counter = 0;
            }
            break;

        case STATE_COAST_MID_MACH:
            if (current_mach < 0.30f) {
                event_counter++;
            } else {
                event_counter = 0;
            }

            if (event_counter >= THRESH_MACH_LOW) {
                current_state = STATE_COAST_LOW_MACH;
                event_counter = 0;
            }
            break;

        case STATE_COAST_LOW_MACH:
            if (last_altitude > current_alt) {
                event_counter++;
            } else {
                event_counter = 0;
            }

            if (event_counter >= THRESH_APOGEE) {
                current_state = STATE_DROGUE;
                event_counter = 0;
                fire_pyro(PYRO_DROGUE_PIN, "APOGEE");
            }
            break;

        case STATE_DROGUE:
            if (current_alt < MAIN_DEPLOY_ALT_M) {
                event_counter++;
            } else {
                event_counter = 0;
            }

            if (event_counter >= THRESH_MAIN) {
                current_state = STATE_MAIN;
                event_counter = 0;
                fire_pyro(PYRO_MAIN_PIN, "MAIN");
            }
            break;

        case STATE_MAIN:
            if (fabsf(current_pres - last_pressure) < 0.5f) {
                event_counter++;
            } else {
                event_counter = 0;
            }

            if (event_counter >= THRESH_LANDING) {
                current_state = STATE_RECOVERY;
                event_counter = 0;
                sd_log_event("LANDED");
                enter_standby_low_power();
            }
            break;

        case STATE_RECOVERY:
            break;
    }

    last_altitude = current_alt;
    last_pressure = current_pres;
}

FlightState get_current_state() {
    return current_state;
}

const char* get_state_name(FlightState state) {
    switch(state) {
        case STATE_STANDBY:         return "STANDBY";
        case STATE_BOOST:           return "BOOST";
        case STATE_COAST_HIGH_MACH: return "COAST_HI";
        case STATE_COAST_MID_MACH:  return "COAST_MID";
        case STATE_COAST_LOW_MACH:  return "COAST_LO";
        case STATE_DROGUE:          return "DROGUE";
        case STATE_MAIN:            return "MAIN";
        case STATE_RECOVERY:        return "RECOVERY";
        default: return "UNKNOWN";
    }
}
