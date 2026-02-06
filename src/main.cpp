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
// CORE 0: ISR (Sensors + Heavy Math + Actuation)
// -------------------------------------------------------------------------
bool flight_control_isr(struct repeating_timer *t) {
    // 1. Create State Container
    RocketState state;
    state.timestamp_ms = millis();
    
    // =================================================================
    // SENSOR 1: IMU (High Speed - 238Hz) - PERSISTENT
    // =================================================================
    // Static variables hold the "Last Known Good" value.
    // If I2C glitches or Wire.requestFrom fails, these retain old data.
    static int16_t ax = 0, ay = 0, az = 0;
    static int16_t gx = 0, gy = 0, gz = 0;
    
    // Pass addresses of statics. The function only updates them if I2C succeeds.
    read_imu_fast(&ax, &ay, &az, &gx, &gy, &gz);
    
    state.accel_x = ax; state.accel_y = ay; state.accel_z = az;
    state.gyro_x = gx;  state.gyro_y = gy;  state.gyro_z = gz;
    
    // =================================================================
    // SENSOR 2: ADC (Continuous DMA) - BUFFERED
    // =================================================================
    // DMA buffer always holds valid data, no static needed here.
    uint16_t raw_adc = dma_adc_get_latest_average();
    float voltage = raw_adc * (3.3f / 4095.0f);
    state.diff_pressure = (voltage - WURTH_OFFSET_V) * WURTH_SCALE_PA_V;

    // =================================================================
    // SENSOR 3: BAROMETER (Medium Speed - 64Hz) - PERSISTENT
    // =================================================================
    // Loop (150Hz) is faster than Sensor (64Hz).
    // Static ensures we don't get 0s in the "gaps" between readings.
    static float last_p_pa = GROUND_P_PA; 
    static float last_t_c = 25.0f;
    
    // Function only updates variables if dps.available() is true
    read_dps368_data(&last_p_pa, &last_t_c);
    
    state.pressure = last_p_pa;
    // Calculate Altitude using the persistent pressure
    float current_alt_m = altitude_from_pressure(state.pressure, GROUND_P_PA, GROUND_T_K);

    // =================================================================
    // SENSOR 4: MAGNETOMETER (Low Speed - 30Hz) - PERSISTENT
    // =================================================================
    static int16_t mx = 0, my = 0, mz = 0;
    static int mag_counter = 0;
    
    mag_counter++;
    if (mag_counter >= 5) {
        // Only ping hardware every 5th loop (150Hz / 5 = 30Hz)
        read_mag(&mx, &my, &mz);
        mag_counter = 0;
    }
    
    state.mag_x = mx; state.mag_y = my; state.mag_z = mz;

    // =================================================================
    // SENSOR 5: GPS (Very Low Speed - 5Hz) - GLOBAL
    // =================================================================
    // Handled by global variable "latest_gps" + mutex.
    GpsState gps_now;
    uint32_t irq = spin_lock_blocking(gps_spinlock);
    memcpy(&gps_now, (void*)&latest_gps, sizeof(GpsState));
    spin_unlock(gps_spinlock, irq);

    // ---------------------------------------------------------------------
    // 7. HEAVY MATH: EKF + AIRBRAKES
    // ---------------------------------------------------------------------
    float dt = 1.0f / 150.0f; // Fixed 150Hz dt
    
    // SCALING: Convert raw 16G int16 to m/s^2
    // formula: raw * (0.732 / 1000) * 9.81
    float az_ms2 = (float)state.accel_z * ACCEL_SCALE_FACTOR;

    // Get current FSM state
    int fsm_state = get_current_state();

    // RUN THE SYSTEM (EKF + PID)
    // Uses the "Zero-Order Held" persistent values
    sys.update(az_ms2, current_alt_m, dt, fsm_state);

    // ACTUATE SERVO
    // Map 0.0-1.0 command to 0-90 degrees
    int servo_angle = (int)(sys.servo_cmd * 90.0f); 
    airbrakeServo.write(servo_angle);

    // ---------------------------------------------------------------------
    // 8. LOGGING & STATE UPDATE
    // ---------------------------------------------------------------------
    // Log the EKF estimates (Smooth) rather than Raw Sensors (Noisy)
    state.kalman_alt = sys.estimated_h;
    state.kalman_vel = sys.estimated_v;
    state.kalman_accel = az_ms2;       
    state.apogee_pred = 0.0f; // Add this to control_system.h if you want to log it
    
    // Update State Machine logic with clean EKF data
    RocketState filtered_state = state; 
    filtered_state.kalman_alt = sys.estimated_h;
    filtered_state.kalman_vel = sys.estimated_v;
    
    state_machine_update(&filtered_state);
    
    // Save final determined state for logging
    state.fsm_state = get_current_state();

    // Push to Ring Buffer for SD Card (Core 1 handles the writing)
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
        telemetry_task(); 
        last_telem_ms = millis();
    }
}