#pragma once
#include "types.hpp"
#include "model.hpp"
#include "smc.hpp"
#include "hysteresis.hpp"
#include "actuator.hpp"
#include "predictor.hpp"
#include "command.hpp"
#include "atmosphere.hpp"
#include "aero_lut.hpp"

/**
 * @file controller.hpp
 * @brief SMC airbrake controller orchestrating predictor, hysteresis, and actuator.
 */

namespace ab {

/** @brief Tunable targets and trim settings for the airbrake controller. */
struct ControllerConfig {
  float target_apogee_m = 3048.0f;
  float k_trim = 0.3f;
  float trim_limit = 0.3f;
  bool use_lagged_u_for_drag = true;
};

/** @brief Full airbrake control stack for one real-time step. */
struct AirbrakesController {
  ControllerConfig cfg;

  ApogeePredictor predictor;
  Hysteresis hyst;
  Actuator1stOrder actuator;

  ModelParams model_params;
  SMCReachingLawParams smc_params;

  float last_pred_no = 0.0f;
  float last_pred_full = 0.0f;
  float last_error = 0.0f;
  bool  last_enabled = false;

  float last_mach = 0.0f;
  float last_F_drag = 0.0f;
  float last_Dm_wo = 0.0f;
  float last_Dm_only = 0.0f;

  float last_u_cmd = 0.0f;
  CmdDebug last_dbg{};

  AirbrakesController(
    const ControllerConfig& c,
    const PlantParams& plant_params,
    const PredictorParams& pred_params,
    const Hysteresis& hyst_params,
    const ActuatorParams& act_params,
    const ModelParams& mp,
    const SMCReachingLawParams& sp
  )
  : cfg(c),
    predictor(plant_params, pred_params),
    hyst(hyst_params),
    actuator(act_params),
    model_params(mp),
    smc_params(sp)
  {}

  /** @brief Run one control cycle and return lagged actuator command. */
  Command step(const EstimatorInput& in, float dt, bool allow_authority) {
    State now{in.h_m, in.v_mps};

    last_pred_no   = predictor.predict_apogee_m(now, 0.0f);
    last_pred_full = predictor.predict_apogee_m(now, 1.0f);

    last_error = last_pred_no - cfg.target_apogee_m;

    bool enabled = hyst.update(last_error);
    enabled = enabled && allow_authority;
    last_enabled = enabled;

    float rho, a_sound;
    Atmosphere::isa(now.h_m, rho, a_sound);

    const float u_for_drag = cfg.use_lagged_u_for_drag ? actuator.y : 0.0f;

    DragLUT::drag_subsystem(
      now.v_mps,
      u_for_drag,
      predictor.plant.p.mass_kg,
      a_sound,
      rho,
      last_mach,
      last_F_drag,
      last_Dm_wo,
      last_Dm_only
    );

    ModelState st{};
    st.h = now.h_m;
    st.v = now.v_mps;
    st.s = last_dbg.s;

    CmdDebug dbg{};
    const float u_cmd = compute_control_command(
      st,
      last_pred_no,
      last_pred_full,
      cfg.target_apogee_m,
      enabled,
      last_Dm_wo,
      last_Dm_only,
      model_params,
      smc_params,
      cfg.k_trim,
      cfg.trim_limit,
      dbg
    );

    last_dbg = dbg;
    last_u_cmd = u_cmd;

    const float u_lagged = actuator.step(u_cmd, dt);

    return Command{u_cmd, u_lagged};
  }
};

}
