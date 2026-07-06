#pragma once
#include "types.hpp"

/**
 * @file hysteresis.hpp
 * @brief Schmitt-trigger gating for SMC airbrake authority.
 */

namespace ab {

/** @brief Enable SMC when apogee error exceeds on/off thresholds. */
struct Hysteresis {
  float on_threshold_m = 15.0f;
  float off_threshold_m = 5.0f;
  bool enabled = false;

  bool update(float error_m) {
    const float on_th  = on_threshold_m;
    const float off_th = (off_threshold_m <= on_threshold_m) ? off_threshold_m : on_threshold_m;

    if (!enabled) {
      if (error_m > on_th) enabled = true;
    } else {
      if (error_m < off_th) enabled = false;
    }
    return enabled;
  }
};

}
