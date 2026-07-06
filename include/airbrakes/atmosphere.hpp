#pragma once
#include <cmath>

/**
 * @file atmosphere.hpp
 * @brief ISA troposphere density and speed of sound.
 */

namespace ab {

struct Atmosphere {
  /** @brief Compute air density and speed of sound at altitude h (m). */
  static void isa(float h_m, float& rho, float& a_sound) {
    constexpr float T0 = 288.15f;
    constexpr float P0 = 101325.0f;
    constexpr float g0 = 9.80665f;
    constexpr float L  = 0.0065f;
    constexpr float R  = 287.058f;
    constexpr float gamma = 1.4f;

    float h = (h_m < 0.0f) ? 0.0f : h_m;
    if (h > 11000.0f) h = 11000.0f;

    float T = T0 - L * h;
    float P = P0 * std::pow(T / T0, g0 / (R * L));
    rho = P / (R * T);
    a_sound = std::sqrt(gamma * R * T);
  }
};

}
