#pragma once
#include <stdint.h>
#include <math.h>

namespace LUT {
    // --- Physics Constants ---
    // You can move specific constants here if they relate to the tables
    
    // --- Look-Up Functions ---
    
    // Get Drag Coefficient (Cd) based on Mach Number
    // Uses Linear Interpolation between breakpoints
    float get_drag_coefficient(float mach);

    // (Optional Future) Get Air Density based on Altitude 
    // float get_air_density(float altitude_m);
    
    // (Optional Future) Get Thrust based on Time
    // float get_thrust_newtons(float time_s);
}