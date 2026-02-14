#include "state_machine.h"
#include "config.h"
#include "sd_logger.h"
#include "telemetry.h" // Needed for power modes
#include "sensors.h"   // Needed for power modes
#include "gps.h"       // Needed for power modes
#include <Arduino.h>

static FlightState current_state = STATE_STANDBY;
static uint32_t state_timer = 0;

void state_machine_init() {
    pinMode(PYRO_DROGUE_PIN, OUTPUT);
    pinMode(PYRO_MAIN_PIN, OUTPUT);
    digitalWrite(PYRO_DROGUE_PIN, LOW);
    digitalWrite(PYRO_MAIN_PIN, LOW);
    current_state = STATE_STANDBY;
}

void fire_pyro(int pin, const char* name) {
    digitalWrite(pin, HIGH);
    sd_log_event(name);
}

// --- POWER MANAGEMENT WRAPPERS ---
void enter_standby_low_power() {
    // sensors_set_low_power(); // Defined in sensors.cpp
    // gps_set_low_power();     // Defined in gps.cpp
    telemetry_set_sleep();   // Defined in telemetry.cpp
}

void exit_standby_low_power() {
    // sensors_set_flight_mode();
    // gps_set_flight_mode();
    telemetry_set_normal();
}

void state_machine_update(RocketState* state) {
    switch (current_state) {
        case STATE_STANDBY:
            // Launch Detect (>3G)
            if (state->acc_z_earth_frame > 30.0f) { 
                current_state = STATE_BOOST;
                exit_standby_low_power(); // Wake up everything!
                sd_log_event("LAUNCH");
            }
            break;

        case STATE_BOOST:
            // Burnout Detect (Negative G)
            if (state->acc_z_earth_frame < -500) {
                current_state = STATE_COAST_HIGH_MACH;
                sd_log_event("MECO");
            }
            break;

        case STATE_COAST_HIGH_MACH:
            // Simple timer or velocity check to transition
            if (state->velocity < 25000) { // < 250 m/s
                 current_state = STATE_COAST_MID_MACH;
            }
            break;

        case STATE_COAST_MID_MACH:
             if (state->velocity < 10000) { // < 100 m/s
                 current_state = STATE_COAST_LOW_MACH;
             }
             break;

        case STATE_COAST_LOW_MACH:
            // Apogee Detect (Velocity goes negative)
            if (state->velocity < -1.0f) {
                state_timer++;
                if (state_timer > 10) { 
                    current_state = STATE_DROGUE;
                    fire_pyro(PYRO_DROGUE_PIN, "APOGEE");
                }
            } else {
                state_timer = 0;
            }
            break;

        case STATE_DROGUE:
            // Main Deploy (<457m)
            if (state->altitude < MAIN_DEPLOY_ALT_M) {
                current_state = STATE_MAIN;
                fire_pyro(PYRO_MAIN_PIN, "MAIN");
            }
            break;
            
        case STATE_MAIN:
            // Landing Detect
            if (abs(state->velocity) < 0.5f) {
                current_state = STATE_RECOVERY;
                sd_log_event("LANDED");
                enter_standby_low_power(); // Save battery
            }
            break;
            
        case STATE_RECOVERY:
            break;
    }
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