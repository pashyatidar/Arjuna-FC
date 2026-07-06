#pragma once
#include <cmath>
#include <cstdint>
#include "types.hpp"

/**
 * @file smc.hpp
 * @brief Sliding-mode reaching law for 2-state airbrake control.
 */

namespace ab {

/** @brief SMC reaching-law parameters for the 2-state error model. */
struct SMCReachingLawParams {
  float C0 = 0.0f;
  float C1 = 0.0f;
  float eta = 0.0f;
  float alpha = 1.0f;
  float K = 0.0f;
  float phi = 0.0f;
  float v_eps = 0.0f;
};

static inline float deadband_v(float v, float v_eps) {
  return (std::fabs(v) <= v_eps) ? 0.0f : v;
}

static inline float theta_saturation(float s, float phi) {
  if (s > phi)  return  1.0f;
  if (s < -phi) return -1.0f;

  if (phi > 0.0f) return s / phi;

  return (s > 0.0f) ? 1.0f : (s < 0.0f ? -1.0f : 0.0f);
}

static inline float reaching_law_h(float s, const SMCReachingLawParams& p) {
  const float th = theta_saturation(s, p.phi);
  const float abs_s = std::fabs(s);

  float pow_term = 0.0f;
  if (abs_s > 0.0f) {
    pow_term = std::pow(abs_s, p.alpha);
  }

  return -(p.eta * pow_term * th) - (p.K * s);
}

struct Vec2 {
  float a0 = 0.0f;
  float a1 = 0.0f;
};

static inline float dotC(const SMCReachingLawParams& p, const Vec2& v) {
  return p.C0 * v.a0 + p.C1 * v.a1;
}

/** @brief Compute SMC control u = (C^T g)^{-1} (-C^T f + h(s)). */
static inline float smc_reaching_law_u(
    const Vec2& x_in,
    const Vec2& fx_in,
    const Vec2& gx_in,
    const SMCReachingLawParams& p,
    float& s_out
) {
  Vec2 x = x_in;
  Vec2 fx = fx_in;
  Vec2 gx = gx_in;

  x.a1  = deadband_v(x.a1,  p.v_eps);
  fx.a1 = deadband_v(fx.a1, p.v_eps);
  gx.a1 = deadband_v(gx.a1, p.v_eps);

  const float s = dotC(p, x);
  const float Ct_f = dotC(p, fx);
  const float Ct_g = dotC(p, gx);

  s_out = s;

  if (std::fabs(Ct_g) < 1e-12f) {
    return 0.0f;
  }

  const float u = (-Ct_f + reaching_law_h(s, p)) / Ct_g;
  return u;
}

}
