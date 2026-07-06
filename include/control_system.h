#pragma once
#include "ekf/EKF.hpp"
#include "airbrakes/controller.hpp"

/**
 * @file control_system.h
 * @brief Vertical EKF and SMC airbrake controller wrapper.
 */

/** @brief State estimation and airbrake command generation. */
class ControlSystem {
public:
    rocket::EKF3 ekf;
    ab::AirbrakesController* controller = nullptr;

    float estimated_h = 0.0f;
    float estimated_v = 0.0f;
    float estimated_az = 0.0f;
    float servo_cmd = 0.0f;

    /** @brief Initialize EKF and airbrake controller. */
    void begin();

    /**
     * @brief Run EKF predict/update and airbrake control step.
     * @param state_id Current FlightState for mode-dependent behavior.
     */
    void update(float acc_z, float baro_alt, float dt, int state_id);
};
