#pragma once
#include <cstdint>
#include <cmath>

/**
 * @file types.hpp
 * @brief Shared types and math helpers for the airbrake controller.
 */

namespace ab {

/** @brief Vertical state (altitude, velocity). */
struct State {
  float h_m;
  float v_mps;
};

/** @brief Estimator output fed to the airbrake controller each tick. */
struct EstimatorInput {
  float h_m;
  float v_mps;
  float rho_kgm3;
  float a_mps2;
  float mach;
};

/** @brief Controller output before and after actuator lag. */
struct Command {
  float u;
  float brake;
};

static inline float clampf(float x, float lo, float hi) {
  return (x < lo) ? lo : (x > hi ? hi : x);
}

static inline float signf(float x) {
  return (x > 0.0f) - (x < 0.0f);
}

}
