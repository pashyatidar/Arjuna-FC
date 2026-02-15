#pragma once
#include <math.h>
#include <stdint.h>

namespace Physics {
    // --- Constants ---
    constexpr float G_EARTH = 9.80665f;
    constexpr float R_GAS   = 287.05f;      // Specific Gas Constant for Dry Air
    constexpr float LAPSE_L = 0.0065f;      // Temp Lapse Rate (K/m)
    constexpr float GAMMA   = 1.4f;         // Heat Capacity Ratio (Air)
    constexpr float P0_STD  = 101325.0f;    // Standard Sea Level Pressure

    // --- Conversions ---
    inline float ms2_to_g(float ms2) { return ms2 / G_EARTH; }
    inline float celsius_to_kelvin(float c) { return c + 273.15f; }
    inline float deg_to_rad(float d) { return d * 0.01745329251f; }

    // --- Altitude (ISA Model) ---
    inline float altitude_from_pressure(float pressure_pa, float ground_p_pa, float ground_t_k) {
        if (ground_p_pa < 1.0f) ground_p_pa = P0_STD; 
        if (pressure_pa < 1.0f) return 0.0f; // Safety

        const float exponent = (R_GAS * LAPSE_L) / G_EARTH; 
        float base = pressure_pa / ground_p_pa;
        float term = 1.0f - powf(base, exponent);
        
        return (ground_t_k / LAPSE_L) * term;
    }

    inline float get_air_density(float altitude_m) {
        if (altitude_m < 0) altitude_m = 0;
        const float rho0 = 1.225f;     // Sea Level Density (kg/m^3)
        const float H_scale = 8500.0f; // Scale Height (m)
        return rho0 * expf(-altitude_m / H_scale);
    }

    // --- Speed of Sound (a) ---
    // a = sqrt(gamma * R * T)
    inline float calculate_speed_of_sound(float temp_k) {
        return sqrtf(GAMMA * R_GAS * temp_k);
    }

    // --- Mach Number (Saint-Venant / Isentropic Flow) ---
    // M = sqrt( (2 / (gamma - 1)) * [ ( (P_diff / P_static) + 1 ) ^ ((gamma - 1) / gamma) - 1 ] )
    inline float calculate_mach(float diff_pressure_pa, float static_pressure_pa) {
        if (diff_pressure_pa <= 0.0f || static_pressure_pa <= 0.0f) return 0.0f;

        float ratio = (diff_pressure_pa / static_pressure_pa) + 1.0f;
        float exponent = (GAMMA - 1.0f) / GAMMA;
        
        float term = powf(ratio, exponent) - 1.0f;
        float factor = 2.0f / (GAMMA - 1.0f);

        float mach_sq = factor * term;
        return (mach_sq > 0.0f) ? sqrtf(mach_sq) : 0.0f;
    }

    // --- True Airspeed (TAS) ---
    // V = M * a
    inline float calculate_tas(float mach, float speed_of_sound) {
        return mach * speed_of_sound;
    }
}