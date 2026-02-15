#include "LUT.h"

namespace LUT {

    // =============================================================
    // TABLE 1: DRAG COEFFICIENT (Cd) vs MACH NUMBER
    // =============================================================
    // Source: OpenRocket Simulation (Example Data)
    // NOTE: Arrays must be the same length!
    static const int CD_TABLE_SIZE = 6;
    
    // X-Axis: Mach Number (Must be increasing order)
    static const float MACH_BP[CD_TABLE_SIZE] = {
        0.00f,  // Low Speed
        0.50f,  // Subsonic
        0.85f,  // Transonic Start
        1.10f,  // Supersonic Spike (Max Drag)
        1.50f,  // Supersonic Decay
        3.00f   // Hypersonic (Clamp)
    };

    // Y-Axis: Drag Coefficient (Cd)
    static const float CD_VALS[CD_TABLE_SIZE] = {
        0.55f,  // Subsonic drag is mostly constant
        0.52f,  // Slight dip before spike (drag divergence)
        0.65f,  // Drag rises fast
        0.78f,  // Max Drag at Mach 1.0-1.2
        0.60f,  // Drag drops as shockwave angles sharpen
        0.45f   // High supersonic drag is lower
    };

    // --- Helper: Linear Interpolation ---
    static float interpolate(float x, const float x_table[], const float y_table[], int size) {
        // 1. Clamp Low (If x is below table range)
        if (x <= x_table[0]) return y_table[0];

        // 2. Clamp High (If x is above table range)
        if (x >= x_table[size - 1]) return y_table[size - 1];

        // 3. Find the segment
        for (int i = 0; i < size - 1; i++) {
            if (x >= x_table[i] && x <= x_table[i+1]) {
                // Linear Interpolation Formula:
                // y = y0 + (x - x0) * (y1 - y0) / (x1 - x0)
                
                float x0 = x_table[i];
                float x1 = x_table[i+1];
                float y0 = y_table[i];
                float y1 = y_table[i+1];

                // Avoid division by zero
                if (x1 == x0) return y0; 

                float slope = (y1 - y0) / (x1 - x0);
                return y0 + slope * (x - x0);
            }
        }
        return y_table[0]; // Should not reach here
    }

    // --- Exposed Function ---
    float get_drag_coefficient(float mach) {
        return interpolate(mach, MACH_BP, CD_VALS, CD_TABLE_SIZE);
    }

}