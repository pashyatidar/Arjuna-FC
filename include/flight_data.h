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
struct __attribute__((packed)) RocketState {
    // --- 1. SYSTEM STATUS ---
    uint32_t timestamp_ms;
    uint8_t  fsm_state;      // 0=Pad, 1=Boost, 2=Coast, etc.

    // --- 2. FILTERED DATA (Best for Telemetry) ---
    float altitude;          // EKF Estimated Height (m)
    float velocity;          // EKF Estimated Vertical Velocity (m/s)
    float accel_z;           // EKF Estimated Vertical Accel (m/s^2)
    float airbrake_extension;// 0.0 (Closed) to 1.0 (Open)

    // --- 3. RAW SENSORS (For Debugging/Blackbox) ---
    // IMU (m/s^2 and rad/s)
    int16_t ax_raw, ay_raw, az_raw; 
    int16_t gx_raw, gy_raw, gz_raw;
    int16_t mx_raw, my_raw, mz_raw;
    
    // Barometer & Pitot
    float pressure_pa;       // Raw Pressure
    float diff_pressure_pa;  // Raw Airspeed Sensor
    float temp_c;            // Barometer Temperature

    // --- 4. GPS DATA ---
    float gps_lat;
    float gps_lon;
    float gps_alt;
    uint8_t gps_sats;
    uint8_t gps_fix;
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

#endif // FLIGHT_DATA_H