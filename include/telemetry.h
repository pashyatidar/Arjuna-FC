#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include "flight_data.h"

// =========================================================
// INITIALIZATION
// =========================================================
bool telemetry_init();

// =========================================================
// TASKS
// =========================================================
// Main task called by Core 1 Loop @ 10 Hz
void telemetry_task(RocketState* state);

// =========================================================
// POWER MANAGEMENT (The missing declarations)
// =========================================================
void telemetry_set_sleep();
void telemetry_set_normal();

#endif // TELEMETRY_H