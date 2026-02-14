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
    uint32_t timestamp_ms;   // Internal "Stopwatch" time
    uint8_t  fsm_state;

    // --- 2. FILTERED DATA (m, m/s, m/s^2) ---
    float altitude;          
    float velocity;          
    float accel_filtered_z;  
    float airbrake_extension;

    // --- 3. CALIBRATED SENSORS (SI UNITS: m/s^2, deg/s, uT) ---
    float ax, ay, az;        // Linear Acceleration
    float gx, gy, gz;        // Angular Velocity
    float mx, my, mz;        // Magnetic Field
    
    float pressure_pa;       
    float diff_pressure_pa;  
    float temp_c;            

    // --- 4. GPS DATA (High Precision & Global Sync) ---
    int32_t  gps_lat;        // Degrees * 1e7
    int32_t  gps_lon;        // Degrees * 1e7
    float    gps_alt;        // MSL Altitude (m)
    uint32_t gps_iTOW;       // Keep this for global sync!
    uint8_t  gps_sats;
    uint8_t  gps_fix;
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