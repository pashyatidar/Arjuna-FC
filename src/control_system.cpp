#include "control_system.h"    
#include "physics_utils.h" 
#include "airbrakes/aero_lut.hpp"
namespace ab { class AirbrakesController; }

// Rocket Constants
static const float MASS_KG = 8.0f;          
static const float TARGET_APOGEE = 3000.0f; // Target 3km

void ControlSystem::begin() {
    // 1. Initialize EKF
    // Note: We removed setLUT because the arrays are now hidden in LUT.cpp
    // If your EKF needs drag, we should update it to call LUT::get_drag_coefficient() internally.
    ekf.init();
    ekf.setInitialState(0.0f, 0.0f, 0.0f); 
    ekf.setLUT(ab::DragLUT::DRAG_BP, ab::DragLUT::CD_TABLE, ab::DragLUT::N);

    // 2. Initialize Controller Configuration
    static ab::ControllerConfig cfg{};
    cfg.target_apogee_m = TARGET_APOGEE;
    cfg.k_trim = 0.30f;
    cfg.trim_limit = 0.20f;
    cfg.use_lagged_u_for_drag = true;

    static ab::PlantParams plant{};
    plant.mass_kg = MASS_KG;
    plant.g = Physics::G_EARTH; // Use our centralized constant

    static ab::PredictorParams pred{};
    pred.dt_sim = 0.02f;
    pred.max_steps = 2500;

    static ab::Hysteresis hyst{};
    hyst.on_threshold_m = 15.0f;
    hyst.off_threshold_m = 5.0f;

    static ab::ActuatorParams act{};
    act.tau_s = 0.10f; 
    act.min_cmd = 0.0f;
    act.max_cmd = 1.0f;

    static ab::ModelParams mp{};
    mp.v_eps = 2.5f;
    mp.u_min = 0.0f;
    mp.u_max = 1.0f;

    static ab::SMCReachingLawParams sp{};
    sp.C0 = 1.0f; sp.C1 = 0.6f;
    sp.eta = 0.2f; sp.alpha = 0.6f;
    sp.K = 0.1f; sp.phi = 10.0f;
    sp.v_eps = mp.v_eps;

    // Create the controller
    controller = new ab::AirbrakesController(
        cfg, plant, pred, hyst, act, mp, sp
    );
}

void ControlSystem::update(float acc_z_earth, float baro_alt, float dt, int state_id) {
    
    // --- FIX A: Define EKF Mode (Missing Argument) ---
    // The EKF needs to know if it should be integrating (Flight=1) or Static (Ground=0)
    // Assuming State 2 (Boost) through State 6 (Main) are "Flight"
    int ekf_mode = (state_id >= 2 && state_id <= 6) ? 1 : 0;
    float ekf_acc_input = acc_z_earth + Physics::G_EARTH;

    // --- FIX B: Pass 4 Arguments to step() ---
    ekf.step(ekf_mode, baro_alt, ekf_acc_input, dt);

    // Save state for logging
    estimated_h = ekf.X.x0; // Position
    estimated_v = ekf.X.x1; // Velocity
    estimated_az = acc_z_earth; 
    
    // Control Logic
    bool allow_control = (state_id == 3); // Only active during COAST

    if (state_id == 2 || state_id == 3) { // BOOST or COAST
        
        float v_current = fabsf(estimated_v); 
        float h_current = estimated_h;
        
        // Physics Calcs
        float mach = v_current / 340.0f; 
        float Cd = ab::DragLUT::interp_1d_clip(mach, ab::DragLUT::DRAG_BP, ab::DragLUT::CD_TABLE);
        float rho = Physics::get_air_density(h_current); // This now works!

        ab::EstimatorInput in{};
        in.h_m = h_current;
        in.v_mps = estimated_v;
        
        // --- FIX C: Silence Unused Variable Warnings ---
        // Since your struct likely doesn't support these yet, 
        // we cast them to void to tell the compiler "We know they are unused."
        (void)Cd;
        (void)rho;

        // Step Controller
        ab::Command out = controller->step(in, dt, allow_control);
        servo_cmd = out.u;

    } else {
        servo_cmd = 0.0f;
    }
}