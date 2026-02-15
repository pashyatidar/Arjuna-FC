#pragma once
#include <cmath>
#include <cstdint>
#include "types.hpp"   // for clampf

namespace ab {

// --- LUT data (exactly from Python) ---
struct DragLUT {
  static constexpr int N = 16;

  // Breakpoints
  static constexpr float DRAG_BP[N] = {
    0.00f, 0.10f, 0.20f, 0.32f, 0.40f, 0.51f, 0.59f, 0.72f,
    0.79f, 0.90f, 1.00f, 1.10f, 1.20f, 1.31f, 1.40f, 1.43f
  };

  // Base drag force table (N)
  static constexpr float DRAG_TABLE[N] = {
    0.00f, 8.38f, 28.31f, 66.57f, 109.25f, 177.49f, 246.10f, 371.85f,
    466.62f, 632.95f, 809.54f, 1005.20f, 1137.94f, 1287.11f, 1429.10f, 1456.74f
  };

  static constexpr float CD_TABLE[N] = { 
      0.60f, 0.58f, 0.56f, 0.55f, 0.54f, 0.53f, 0.52f, 0.58f, 
      0.65f, 0.72f, 0.78f, 0.70f, 0.62f, 0.55f, 0.50f, 0.48f 
  };

  // Delta drag force table at full extension (N)
  static constexpr float DELTA_DRAG_TABLE[N] = {
    0.00f, 3.9863f, 13.9077f, 31.2061f, 46.1151f, 77.2721f, 103.3436f, 168.1506f,
    215.4935f, 303.5704f, 374.7430f, 495.5743f, 614.0565f, 721.6130f, 802.0978f, 821.3397f
  };

  // Clip + linear interpolation exactly like interp_1d_clip + np.interp
  static inline float interp_1d_clip(float x, const float* bp, const float* table) {
    if (x <= bp[0]) return table[0];
    if (x >= bp[N - 1]) return table[N - 1];

    // Find segment [i, i+1] such that bp[i] <= x < bp[i+1]
    int i = 0;
    for (; i < N - 1; ++i) {
      if (x < bp[i + 1]) break;
    }

    const float x0 = bp[i];
    const float x1 = bp[i + 1];
    const float y0 = table[i];
    const float y1 = table[i + 1];

    const float t = (x - x0) / (x1 - x0);
    return y0 + t * (y1 - y0);
  }

  static inline float drag_lut(float mach) {
    return interp_1d_clip(mach, DRAG_BP, DRAG_TABLE);
  }

  static inline float delta_drag_lut(float mach) {
    return interp_1d_clip(mach, DRAG_BP, DELTA_DRAG_TABLE);
  }

  // Matches Python drag_subsystem():
  // Returns: mach, F_drag_signed (N), Dm_wo, Dm_only
  static inline void drag_subsystem(
      float v_mps,
      float u_with_lag,
      float mass_kg,
      float a_sound,
      float& mach_out,
      float& F_drag_out,
      float& Dm_wo_out,
      float& Dm_only_out
  ) {
    // mach = abs(v)/a_sound
    const float v_abs = std::fabs(v_mps);
    const float mach = (a_sound > 1e-6f) ? (v_abs / a_sound) : 0.0f;

    const float F_wo    = drag_lut(mach);        // N
    const float F_delta = delta_drag_lut(mach);  // N at full extension

    const float u = clampf(u_with_lag, 0.0f, 1.0f);
    const float F_mag = F_wo + u * F_delta;

    float F_drag = 0.0f;
    float sgn = 0.0f;

    if (v_mps > 0.0f) {
      F_drag = -F_mag;
      sgn = 1.0f;
    } else if (v_mps < 0.0f) {
      F_drag = +F_mag;
      sgn = -1.0f;
    } else {
      F_drag = 0.0f;
      sgn = 0.0f;
    }

    // Dm_wo  = -(sgn * F_wo) / m
    // Dm_only= -(sgn * F_delta) / m
    const float inv_m = (mass_kg > 1e-6f) ? (1.0f / mass_kg) : 0.0f;
    const float Dm_wo   = -(sgn * F_wo) * inv_m;
    const float Dm_only = -(sgn * F_delta) * inv_m;

    mach_out = mach;
    F_drag_out = F_drag;
    Dm_wo_out = Dm_wo;
    Dm_only_out = Dm_only;
  }
};

// out-of-class definitions for constexpr arrays
constexpr float DragLUT::DRAG_BP[DragLUT::N];
constexpr float DragLUT::DRAG_TABLE[DragLUT::N];
constexpr float DragLUT::CD_TABLE[DragLUT::N];
constexpr float DragLUT::DELTA_DRAG_TABLE[DragLUT::N];

} // namespace ab
