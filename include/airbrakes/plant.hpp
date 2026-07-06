#pragma once
#include <cmath>
#include "types.hpp"
#include "aero_lut.hpp"
#include "atmosphere.hpp"

/**
 * @file plant.hpp
 * @brief Vertical coast plant model with drag LUT integration.
 */

namespace ab {

struct PlantParams {
  float mass_kg;
  float g = 9.80665f;
};

/** @brief Euler-integrated vertical dynamics for apogee prediction. */
struct PlantModel {
  PlantParams p;

  explicit PlantModel(const PlantParams& params) : p(params) {}

  float accel(const State& x, float brake01) const {
    float rho, a_sound;
    Atmosphere::isa(x.h_m, rho, a_sound);

    float mach = 0.0f;
    float F_drag = 0.0f;
    float Dm_wo = 0.0f;
    float Dm_only = 0.0f;

    DragLUT::drag_subsystem(
      x.v_mps,
      brake01,
      p.mass_kg,
      a_sound,
      rho,
      mach,
      F_drag,
      Dm_wo,
      Dm_only
    );

    const float inv_m = (p.mass_kg > 1e-6f) ? (1.0f / p.mass_kg) : 0.0f;
    const float a_drag = F_drag * inv_m;

    return (-p.g + a_drag);
  }

  void step(State& x, float brake01, float dt) const {
    const float a = accel(x, brake01);
    x.h_m   += x.v_mps * dt;
    x.v_mps += a * dt;
  }
};

}
