#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>
#include "types.hpp"

/**
 * @file aero_lut.hpp
 * @brief Mach-dependent drag LUT and airbrake delta-Cd model.
 */

namespace ab {

/** @brief Baseline and incremental drag lookup for SMC plant. */
struct DragLUT {
  static constexpr int N = 23;

  static constexpr float A0 = 0.0020f;
  static constexpr float A_REF = 0.0176f;

  static constexpr float DRAG_BP[N] = {
    0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35,
    0.40, 0.45, 0.50, 0.55, 0.60, 0.65, 0.70, 0.75,
    0.80, 0.85, 0.90, 0.95, 1.00, 1.05, 1.10
  };

  static constexpr float CD_TABLE[N] = {
    1.38, 0.501, 0.502, 0.504, 0.507, 0.509, 0.513,
    0.517, 0.522, 0.528, 0.534, 0.541, 0.549, 0.557,
    0.566, 0.575, 0.586, 0.597, 0.608, 0.616, 0.625,
    0.664, 0.664
  };

  static inline float interp_1d_clip(float x, const float* bp, const float* table) {
    if (x <= bp[0]) return table[0];
    if (x >= bp[N - 1]) return table[N - 1];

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

  static inline float get_cd0(float mach) {
    return interp_1d_clip(mach, DRAG_BP, CD_TABLE);
  }

  static inline float cd_delta(float mach, float u) {
    float u_clamped = (u < 0.0f) ? 0.0f : (u > 1.0f ? 1.0f : u);

    float Ma = mach;
    float Ma2 = Ma * Ma;
    float Ma3 = Ma2 * Ma;
    float u2 = u_clamped * u_clamped;
    float u3 = u2 * u_clamped;

    return (
        9.6187f  * Ma * u_clamped
      - 19.0139f * Ma2 * u_clamped
      + 1.1245f  * Ma * u2
      + 10.2736f * Ma3 * u_clamped
      + 3.7661f  * Ma2 * u2
      - 3.0457f  * Ma * u3
    );
  }

  /** @brief Compute signed drag force and per-component decelerations. */
  static inline void drag_subsystem(
      float v_mps,
      float u_with_lag,
      float mass_kg,
      float a_sound,
      float rho,
      float& mach_out,
      float& F_drag_out,
      float& Dm_wo_out,
      float& Dm_only_out
  ) {
    const float v_abs = std::fabs(v_mps);
    const float a_safe = (a_sound > 1e-6f) ? a_sound : 340.0f;
    const float mach = v_abs / a_safe;

    const float q = 0.5f * rho * v_mps * v_mps;

    float Cd0 = get_cd0(mach);
    float F_wo_mag = q * A_REF * Cd0;

    float u = (u_with_lag < 0.0f) ? 0.0f : (u_with_lag > 1.0f ? 1.0f : u_with_lag);
    float dCd = cd_delta(mach, u);
    float A_u = A0 * u;

    float F_delta_mag = 2 * q * A_u * dCd;

    float F_mag = F_wo_mag + F_delta_mag;

    float F_drag = 0.0f;
    float sgn = 0.0f;

    if (v_mps > 0.0f) {
      F_drag = -F_mag;
      sgn = 1.0f;
    } else if (v_mps < 0.0f) {
      F_drag = +F_mag;
      sgn = -1.0f;
    }

    const float inv_m = (mass_kg > 1e-6f) ? (1.0f / mass_kg) : 0.0f;

    float Dm_wo   = -(sgn * F_wo_mag) * inv_m;
    float Dm_only = -(sgn * F_delta_mag) * inv_m;

    mach_out = mach;
    F_drag_out = F_drag;
    Dm_wo_out = Dm_wo;
    Dm_only_out = Dm_only;
  }
};

constexpr float DragLUT::DRAG_BP[DragLUT::N];
constexpr float DragLUT::CD_TABLE[DragLUT::N];

}
