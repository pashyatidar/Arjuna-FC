#include "control_system.h"
#include "airbrakes/aero_lut.hpp" 

// ================================================================
// CONFIGURATION (Fill these with your real rocket data!)
// ================================================================

// Drag Coefficient Table for EKF (Mach vs Cd)
static const float MACH_BP[] = {0.0f, 0.5f, 1.0f, 2.0f};
static const float CD_TABLE[] = {0.5f, 0.45f, 0.7f, 0.4f}; // Placeholder!

// Rocket Physics
static const float MASS_KG = 29.456f;
static const float TARGET_APOGEE = 9300.0f; 

void ControlSystem::begin() {
    // 1. Initialize EKF
    ekf.init();
    ekf.setLUT(MACH_BP, CD_TABLE, 4);
    ekf.setInitialState(0, 0, 0); // Start at 0m, 0m/s

    // 2. Initialize Airbrakes Configuration (Static to persist in memory)
    static ab::ControllerConfig cfg{};
    cfg.target_apogee_m = TARGET_APOGEE;
    cfg.k_trim = 0.30f;
    cfg.trim_limit = 0.20f;
    cfg.use_lagged_u_for_drag = true;

    static ab::PlantParams plant{};
    plant.mass_kg = MASS_KG;
    plant.g = 9.80665f;

    static ab::PredictorParams pred{};
    pred.dt_sim = 0.02f;
    pred.max_steps = 2500;

    static ab::Hysteresis hyst{};
    hyst.on_threshold_m = 15.0f;
    hyst.off_threshold_m = 5.0f;

    static ab::ActuatorParams act{};
    act.tau_s = 0.10f; // Servo speed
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

void ControlSystem::update(float acc_z, float baro_alt, float dt, int state_id) {
    // --- 1. Update EKF ---
    // Map Flight State to EKF Mode: 1=Boost, 2=Coast, 0=Others
    int ekf_mode = 0;
    if (state_id == 1) ekf_mode = 1; 
    else if (state_id == 2) ekf_mode = 2;

    ekf.step(ekf_mode, baro_alt, acc_z, dt);
    
    // Save estimates for logging
    estimated_h = ekf.X.x0;
    estimated_v = ekf.X.x1;
    estimated_az= acc_z; // Just for telemetry, not used in control law

    // --- 2. Update Airbrakes ---
    // Only allow control if in COAST (2) and moving UP
    bool allow_control = (state_id == 2 && estimated_v > 0);

    ab::EstimatorInput in{};
    in.h_m = estimated_h;
    in.v_mps = estimated_v;

    ab::Command out = controller->step(in, dt, allow_control);
    
    servo_cmd = out.u;
}