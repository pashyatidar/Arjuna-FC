#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include "flight_data.h"

void state_machine_init();
void state_machine_update(RocketState* state);
FlightState get_current_state();
const char* get_state_name(FlightState state);

#endif