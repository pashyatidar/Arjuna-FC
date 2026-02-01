#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include "flight_data.h"

// Init
bool sd_logger_init();

// Log Unified Packet
void sd_log_data(RocketState* state);

// Log Text Event
void sd_log_event(const char* msg);

#endif