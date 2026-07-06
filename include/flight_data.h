#ifndef FLIGHT_DATA_H
#define FLIGHT_DATA_H

#include <stdint.h>

/**
 * @file flight_data.h
 * @brief Shared telemetry structs and flight-state enum.
 */

/** @brief Flight-phase states for the deployment FSM. */
typedef enum {
    STATE_STANDBY = 0,
    STATE_BOOST = 1,
    STATE_COAST_HIGH_MACH = 2,
    STATE_COAST_MID_MACH = 3,
    STATE_COAST_LOW_MACH = 4,
    STATE_DROGUE = 5,
    STATE_MAIN = 6,
    STATE_RECOVERY = 7
} FlightState;

/** @brief Packed 150 Hz telemetry record written to SD and LoRa. */
struct __attribute__((packed)) RocketState {
    uint32_t timestamp_ms;
    uint8_t  fsm_state;

    float altitude;
    float velocity;
    float acc_z_earth_frame;

    float airbrake_extension;

    float mach_number;
    float airspeed_tas;
    float tilt_angle_deg;

    float ax_body, ay_body, az_body;
    float gx_deg, gy_deg, gz_deg;
    float mx_ut, my_ut, mz_ut;

    float pressure_pa;
    float temp_c;
    float diff_pressure_pa;

    uint8_t drogue_continuity;
    uint8_t main_continuity;

    int32_t  gps_lat;
    int32_t  gps_lon;
    float    gps_alt;
    uint32_t gps_iTOW;
    uint8_t  gps_sats;
    uint8_t  gps_fix;
};

/** @brief Thread-safe GPS snapshot shared between cores. */
struct __attribute__((packed)) GpsState {
    uint32_t iTOW;
    int32_t  lat;
    int32_t  lon;
    int32_t  alt_msl;
    uint8_t  fix_type;
    uint8_t  num_sats;
    bool     updated;
};

#endif
