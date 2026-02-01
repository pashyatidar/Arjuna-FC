#ifndef GPS_H
#define GPS_H

#include <stdint.h>
#include "flight_data.h"

// =========================================================
// INITIALIZATION
// =========================================================
bool gps_init();

// =========================================================
// UBX PARSER TASK (Called from Core 0 Loop)
// =========================================================
// Reads UART, parses binary packets, updates 'latest_gps'
void gps_ubx_task();

// =========================================================
// POWER
// =========================================================
void gps_set_rate(uint8_t hz);

#endif // GPS_H