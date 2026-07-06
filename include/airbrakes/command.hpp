#pragma once
#include <cmath>
#include "types.hpp"
#include "model.hpp"
#include "smc.hpp"

/**
 * @file command.hpp
 * @brief Feedforward, SMC trim, and command composition for airbrakes.
 */

namespace ab {

/** @brief Feedforward extension from no-brake and full-brake apogee predictions. */
static inline float compute_u_ff(float pred_no, float pred_full, float target) {
  const float den = pred_no - pred_full;
  float u_ff = 0.0f;

  if (den > 1e-6f) {
    u_ff = (pred_no - target) / den;
  }

  return clampf(u_ff, 0.0f, 1.0f);
}

static inline void compute_u_trim(
    const ModelState& st,
    float Dm_wo,
    float Dm_only,
    float pred_no,
    float target,
    const ModelParams& params,
    const SMCReachingLawParams& smc_params,
    float k_trim,
    float trim_limit,
    float& u_trim_out,
    float& u_smc_out,
    float& s_out
) {
  const float apogee_error = pred_no - target;
  const float v_db = deadband_v(st.v, params.v_eps);

  const Vec2 x{apogee_error, v_db};
  const Vec2 fx{st.v, Dm_wo};
  const Vec2 gx{0.0f, Dm_only};

  float s = 0.0f;
  const float u_smc = smc_reaching_law_u(x, fx, gx, smc_params, s);

  const float u_trim = clampf(k_trim * u_smc, -trim_limit, +trim_limit);

  u_trim_out = u_trim;
  u_smc_out = u_smc;
  s_out = s;
}

static inline float compose_u_cmd(float u_ff, float u_trim, float u_min, float u_max) {
  return clampf(u_ff + u_trim, u_min, u_max);
}

/** @brief Compute final airbrake command with optional SMC authority. */
static inline float compute_control_command(
    const ModelState& st,
    float pred_no,
    float pred_full,
    float target,
    bool enabled,
    float Dm_wo,
    float Dm_only,
    const ModelParams& params,
    const SMCReachingLawParams& smc_params,
    float k_trim,
    float trim_limit,
    CmdDebug& dbg_out
) {
  CmdDebug dbg;
  dbg.enabled = enabled;
  dbg.err = (pred_no - target);

  if (!enabled) {
    dbg.u_ff = 0.0f;
    dbg.u_smc = 0.0f;
    dbg.u_trim = 0.0f;
    dbg.s = st.s;
    dbg_out = dbg;
    return 0.0f;
  }

  const float u_ff = compute_u_ff(pred_no, pred_full, target);

  float u_trim = 0.0f, u_smc = 0.0f, s = 0.0f;
  compute_u_trim(
      st,
      Dm_wo,
      Dm_only,
      pred_no,
      target,
      params,
      smc_params,
      k_trim,
      trim_limit,
      u_trim,
      u_smc,
      s
  );

  const float u_cmd = compose_u_cmd(u_ff, u_trim, params.u_min, params.u_max);

  dbg.u_ff = u_ff;
  dbg.u_smc = u_smc;
  dbg.u_trim = u_trim;
  dbg.s = s;

  dbg_out = dbg;
  return u_cmd;
}

}
