#ifndef FLIGHT_DATA_H
#define FLIGHT_DATA_H

#include <stdint.h>

// =========================================================
// FLIGHT STATES (RESTORED ORIGINAL)
// =========================================================
typedef enum {
    STATE_STANDBY = 0,         // On pad
    STATE_BOOST = 1,           // Motor burning
    STATE_COAST_HIGH_MACH = 2, // Mach > 0.8
    STATE_COAST_MID_MACH = 3,  // 0.4 < Mach < 0.8 (Airbrakes?)
    STATE_COAST_LOW_MACH = 4,  // Mach < 0.4
    STATE_DROGUE = 5,          // Apogee
    STATE_MAIN = 6,            // Main Chute
    STATE_RECOVERY = 7         // Landed
} FlightState;

// =========================================================
// UNIFIED ROCKET STATE (150 Hz)
// =========================================================
struct __attribute__((packed, aligned(4))) RocketState {
    // --- METADATA ---
    uint32_t timestamp_ms;
    uint8_t  fsm_state;      // Current Flight State

    // --- RAW SENSORS (INPUT) ---
    int16_t accel_x;         // m/s² * 100
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;          // deg/s * 100
    int16_t gyro_y;
    int16_t gyro_z;
    int16_t mag_x;           // µT * 100
    int16_t mag_y;
    int16_t mag_z;
    float   diff_pressure;   // Pascals (Wurth Sensor)
    float   pressure;        // Pascals (Baro)

    // --- MATH RESULTS (OUTPUT) ---
    float   kalman_alt;      // Estimated Altitude (m)
    float   kalman_vel;      // Estimated Velocity (m/s)
    float   kalman_accel;    // Estimated Net Accel (m/s²)
    float   apogee_pred;     // Predicted Apogee (m)
};

// =========================================================
// GPS SNAPSHOT (Shared Atomic)
// =========================================================
struct __attribute__((packed)) GpsState {
    uint32_t iTOW;          // GPS Time of Week
    int32_t  lat;           // Latitude (deg * 10^7)
    int32_t  lon;           // Longitude (deg * 10^7)
    int32_t  alt_msl;       // Altitude MSL (mm)
    uint8_t  fix_type;      // 3 = 3D Fix
    uint8_t  num_sats;
    bool     updated;       // New data flag
};

// =========================================================
// TELEMETRY PACKET (10 Hz)
// =========================================================
struct __attribute__((packed)) TelemetryPacket {
    uint16_t sync;          // 0xB562
    uint8_t  state;
    int16_t  accel_z;       // Raw Accel
    float    alt;           // Kalman Altitude
    float    vel;           // Kalman Velocity
    int32_t  lat;           // GPS Lat
    int32_t  lon;           // GPS Lon
    uint8_t  checksum;
};

#endif // FLIGHT_DATA_H