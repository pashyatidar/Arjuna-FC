#include <Arduino.h>
#include <hardware/adc.h>
#include <hardware/watchdog.h>
#include <pico/stdlib.h>
#include <string.h> 
#include <Servo.h>         
#include <math.h>          

#include "config.h"
#include "flight_data.h"
#include "buffer_manager.h"
#include "sensors.h"
#include "gps.h"
#include "sd_logger.h"
#include "telemetry.h"
#include "state_machine.h"
#include "dma_manager.h"
#include "control_system.h" 

// --- CONFIG ---
#define PIN_SERVO 2        
// LSM9DS1 Sensitivity at 16G range is ~0.732 mg/LSB
#define ACCEL_SCALE_FACTOR (0.732f / 1000.0f * 9.80665f) 

// Globals
float GROUND_P_PA = 101325.0f; // Will be updated in setup()
float GROUND_T_K  = 310.5f;    // Will be updated in setup()

int gps_spinlock_id;
ControlSystem sys;         
Servo airbrakeServo; 
RocketState latest_telemetry_packet;      

// Helper: Convert Pressure (Pa) to Altitude (m)
float altitude_from_pressure(float pressure_pa, float p0_pa, float T0_k) {
    const float lapse_rate = 0.0065f;
    const float R = 287.05f;
    const float g = 9.80665f;
    
    // exponent = (R * lapse_rate) / g
    const float exponent =  (R * lapse_rate) / g; 

    // Avoid division by zero
    if (p0_pa < 1.0f) p0_pa = 101325.0f;

    float base = pressure_pa / p0_pa;
    float term = 1.0f - pow(base, exponent);
    
    return (T0_k / lapse_rate) * term;
}

// -------------------------------------------------------------------------
// CORE 0: ISR (Sensors + Heavy Math + Actuation) - 150 Hz
// -------------------------------------------------------------------------
bool flight_control_isr(struct repeating_timer *t) {
    
    // =================================================================
    // 1. SENSOR READS (With Static Persistence)
    // =================================================================
    
    // --- IMU (High Speed - 238Hz) ---
    // Static ensures that if I2C fails momentarily, we keep the last good data.
    static int16_t ax = 0, ay = 0, az = 0;
    static int16_t gx = 0, gy = 0, gz = 0;
    read_imu_fast(&ax, &ay, &az, &gx, &gy, &gz);

    // --- BAROMETER (Medium Speed - 64Hz) ---
    // Static ensures we don't get 0s in the gaps between updates.
    static float last_p_pa = GROUND_P_PA; 
    static float last_t_c = 25.0f;
    read_dps368_data(&last_p_pa, &last_t_c);
    
    // --- MAGNETOMETER (Low Speed - 30Hz) ---
    static int16_t mx = 0, my = 0, mz = 0;
    static int mag_counter = 0;
    mag_counter++;
    if (mag_counter >= 5) {
        read_mag(&mx, &my, &mz);
        mag_counter = 0;
    }

    // --- PITOT (DMA Buffer - Continuous) ---
    uint16_t raw_adc = dma_adc_get_latest_average();
    float voltage = raw_adc * (3.3f / 4095.0f);
    float pitot_pa = (voltage - WURTH_OFFSET_V) * WURTH_SCALE_PA_V;

    // --- GPS (Global Snapshot) ---
    GpsState gps_now;
    uint32_t irq = spin_lock_blocking(gps_spinlock);
    memcpy(&gps_now, (void*)&latest_gps, sizeof(GpsState));
    spin_unlock(gps_spinlock, irq);

    // =================================================================
    // 2. MATH & CONTROL SYSTEM (The Brain)
    // =================================================================
    float dt = 1.0f / 150.0f; // Fixed Step

    // Calculate Altitude (AGL) from Pressure
    float current_alt_m = altitude_from_pressure(last_p_pa, GROUND_P_PA, GROUND_T_K);
    
    // Scale Accel to m/s^2 (EKF Input)
    float az_ms2 = (float)az * ACCEL_SCALE_FACTOR;

    // Run EKF + Airbrakes
    int fsm_state = get_current_state();
    sys.update(az_ms2, current_alt_m, dt, fsm_state);

    // Actuate Servo
    int servo_angle = (int)(sys.servo_cmd * 90.0f); 
    airbrakeServo.write(servo_angle);

    // =================================================================
    // 3. PACKET POPULATION (For Telemetry & SD)
    // =================================================================
    RocketState state;
    state.timestamp_ms = millis();
    state.fsm_state    = (uint8_t)fsm_state;

    // --- A. FILTERED DATA (Best for Telemetry) ---
    state.altitude           = sys.estimated_h;      // EKF Height
    state.velocity           = sys.estimated_v;      // EKF Velocity
    state.accel_z            = az_ms2;               // Scaled Accel
    state.airbrake_extension = sys.servo_cmd;        // 0.0 to 1.0

    // --- B. RAW DATA (For Debugging) ---
    state.ax_raw = ax; state.ay_raw = ay; state.az_raw = az;
    state.gx_raw = gx; state.gy_raw = gy; state.gz_raw = gz;
    state.mx_raw = mx; state.my_raw = my; state.mz_raw = mz;
    
    state.pressure_pa      = last_p_pa;
    state.temp_c           = last_t_c;
    state.diff_pressure_pa = pitot_pa;

    // --- C. GPS DATA ---
    state.gps_lat  = gps_now.lat;
    state.gps_lon  = gps_now.lon;
    state.gps_alt  = gps_now.alt_msl / 1000.0f; // Convert mm to meters
    state.gps_sats = gps_now.num_sats;
    state.gps_fix  = gps_now.fix_type;

    // =================================================================
    // 4. LOGGING & STATE UPDATES
    // =================================================================
    
    // Update State Machine with clean EKF data
    // (We cast to RocketState* because your FSM expects it)
    state_machine_update(&state);
    
    // Push to Buffer (SD Logger & Telemetry on Core 1 will grab this)
    sd_buffer.push(state);

    return true; 
}
void loop() {
    gps_ubx_task(); 
    watchdog_update();
}

void setup() {   
    dma_adc_init(); 
    
    gps_spinlock_id = spin_lock_claim_unused(true);
    gps_spinlock = spin_lock_init(gps_spinlock_id);
    sd_buffer.init();
    
    sensors_init();
    gps_init();
    state_machine_init();
    
    sys.begin(); 
    airbrakeServo.attach(PIN_SERVO);
    airbrakeServo.write(0); 
    
    // --- CRITICAL: CALIBRATION STEP ---
    // We must measure the pressure ON THE PAD to know where "0 meters" is.
    Serial.println("Calibrating Ground Pressure...");
    float p_sum = 0;
    float t_sum = 0;
    int samples = 50;
    
    for(int i=0; i<samples; i++) {
        float p, t;
        read_dps368_data(&p, &t);
        p_sum += p;
        t_sum += t;
        delay(10);
    }
    
    if (samples > 0) {
        GROUND_P_PA = p_sum / samples;
        // Convert Celsius to Kelvin
        GROUND_T_K = (t_sum / samples) + 273.15f; 
    }
    // -----------------------------------

    static struct repeating_timer timer;
    add_repeating_timer_us(-6666, flight_control_isr, NULL, &timer);
}

void setup1() {
    delay(2000); 
    sd_logger_init();
    telemetry_init();
}

void loop1() {
    static uint32_t last_telem_ms = 0;
    
    RocketState data;
    while (sd_buffer.pop(data)) {
        sd_log_data(&data);
    }
    
    if (millis() - last_telem_ms > 100) {
        telemetry_task(&latest_telemetry_packet); 
        last_telem_ms = millis();
    }
}