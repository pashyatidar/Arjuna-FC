#pragma once
#include <cstdint>

/**
 * @file model.hpp
 * @brief SMC model state, limits, and command debug payload.
 */

namespace ab {

struct ModelState {
  float h = 0.0f;
  float v = 0.0f;
  float s = 0.0f;
};

struct ModelParams {
  float v_eps = 0.0f;
  float u_min = 0.0f;
  float u_max = 1.0f;
};

struct CmdDebug {
  bool enabled = false;
  float err = 0.0f;
  float u_ff = 0.0f;
  float u_smc = 0.0f;
  float u_trim = 0.0f;
  float s = 0.0f;
};

}
