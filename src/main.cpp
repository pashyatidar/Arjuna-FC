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
#include "orientation.h"

#define PIN_SERVO 2

float GROUND_P_PA = 101325.0f;
float GROUND_T_K  = 310.5f;    

int gps_spinlock_id;
ControlSystem sys;         
Servo airbrakeServo; 
RocketState latest_telemetry_packet;
Orientation attitude;      

float altitude_from_pressure(float pressure_pa, float p0_pa, float T0_k) {
    const float lapse_rate = 0.0065f;
    const float R = 287.05f;
    const float g = 9.80665f;
    const float exponent =  (R * lapse_rate) / g; 

    if (p0_pa < 1.0f) p0_pa = 101325.0f;

    float base = pressure_pa / p0_pa;
    float term = 1.0f - pow(base, exponent);
    
    return (T0_k / lapse_rate) * term;
}

bool flight_control_isr(struct repeating_timer *t) {
    // 1. SENSORS (Body Frame)
    // -----------------------
    static float ax = 0, ay = 0, az = 0; // m/s^2
    static float gx = 0, gy = 0, gz = 0; // deg/s
    read_imu_calibrated(&ax, &ay, &az, &gx, &gy, &gz);

    static float last_p_pa = GROUND_P_PA; 
    static float last_t_c = 25.0f;
    read_dps368_data(&last_p_pa, &last_t_c);
    
    static int16_t mx_raw = 0, my_raw = 0, mz_raw = 0;
    static int mag_counter = 0;
    mag_counter++;
    if (mag_counter >= 5) {
        read_mag(&mx_raw, &my_raw, &mz_raw);
        mag_counter = 0;
    }
    // Scale to uT
    float mx = (float)mx_raw * 0.01f;
    float my = (float)my_raw * 0.01f;
    float mz = (float)mz_raw * 0.01f;

    // Pitot
    uint16_t raw_adc = dma_adc_get_latest_average();
    float voltage = raw_adc * (3.3f / 4095.0f);
    // Note: Assuming config.h defines these constants
    float pitot_pa = (voltage - MPX_OFFSET_V) * MPX_SCALE_FACTOR;
    if (pitot_pa < 0) pitot_pa = 0;

    // GPS Snapshot
    GpsState gps_now;
    uint32_t irq = spin_lock_blocking(gps_spinlock);
    memcpy(&gps_now, (void*)&latest_gps, sizeof(GpsState));
    spin_unlock(gps_spinlock, irq);

    // 2. ORIENTATION & PHYSICS (Earth Frame)
    // --------------------------------------
    float dt = 1.0f / 150.0f; 

    // Convert to Gs for the Madgwick Filter
    float ax_g = ax / 9.80665f; 
    float ay_g = ay / 9.80665f; 
    float az_g = az / 9.80665f; 

    // Update Filter (Inputs: deg/s, Gs, seconds)
    attitude.update(gx, gy, gz, ax_g, ay_g, az_g, dt);
    
    // Compute Vertical Acceleration (Logic from .ino file)
    // attitude.lin_acc_z is now populated with TRUE vertical accel (m/s^2)
    attitude.computeTrueVertical(ax_g, ay_g, az_g);
    float true_acc_z = attitude.lin_acc_z;

    // Altitude
    float current_alt_m = altitude_from_pressure(last_p_pa, GROUND_P_PA, GROUND_T_K);
    
    // 3. CONTROL SYSTEM
    // -----------------
    int fsm_state = get_current_state();
    
    // FIX: Feed TRUE vertical accel, not raw body Z
    sys.update(true_acc_z, current_alt_m, dt, fsm_state);

    // Actuate
    int servo_angle = (int)(sys.servo_cmd * 90.0f); 
    airbrakeServo.write(servo_angle);

    // 4. PACKET POPULATION
    // --------------------
    RocketState state;
    state.timestamp_ms = millis();
    state.fsm_state    = (uint8_t)fsm_state;

    // Control Data
    state.altitude           = sys.estimated_h;      
    state.velocity           = sys.estimated_v;      
    state.acc_z_earth_frame  = true_acc_z;        // Stores correct vertical accel
    state.airbrake_extension = sys.servo_cmd;        

    // Raw Body Sensors
    state.ax_body = ax; state.ay_body = ay; state.az_body = az;
    state.gx_deg = gx;  state.gy_deg = gy;  state.gz_deg = gz;
    state.mx_ut = mx;   state.my_ut = my;   state.mz_ut = mz;
    
    // Environmental
    state.pressure_pa      = last_p_pa;
    state.temp_c           = last_t_c;
    state.diff_pressure_pa = pitot_pa;

    // GPS
    state.gps_lat  = gps_now.lat;
    state.gps_lon  = gps_now.lon;
    state.gps_alt  = (float)gps_now.alt_msl / 1000.0f; 
    state.gps_iTOW = gps_now.iTOW;
    state.gps_sats = gps_now.num_sats;
    state.gps_fix  = gps_now.fix_type;

    // Orientation Debug
    state.tilt_angle_deg = attitude.pitch; // Or calculate total tilt from R matrix if needed
    // Note: You can add quaternion logging here if you added fields to RocketState
    // state.q0 = attitude.q0; ...

    // 5. LOGGING
    // ----------
    state_machine_update(&state);
    buffer_push_state(state);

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
    buffer_manager_init(); // Ensure this calls the lock init inside!
    
    sensors_init();
    gps_init();
    state_machine_init();
    
    sys.begin(); 
    airbrakeServo.attach(PIN_SERVO);
    airbrakeServo.write(0); 
    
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
        GROUND_T_K = (t_sum / samples) + 273.15f; 
    }

    static struct repeating_timer timer;
    // POSITIVE 6666 = Strict 150Hz Timing
    add_repeating_timer_us(6666, flight_control_isr, NULL, &timer);
}

void setup1() {
    delay(2000); 
    sd_logger_init();
    telemetry_init();
}

void loop1() {
    static uint32_t last_telem_ms = 0;
    RocketState latest_data;
    bool has_new_data = false;
    RocketState queue_item;

    // Thread-Safe Pop
    while (buffer_pop_state(queue_item)) { 
        sd_log_data(&queue_item);
        latest_data = queue_item;
        has_new_data = true;
    }
    
    if (!has_new_data) {
        // If buffer empty, just re-send last known good packet? 
        // Better: Only send if we actually have data, OR use latest_telemetry_packet 
        // which might be updated by Core 0 via a different mechanism?
        // Current logic is fine: it repeats the last logged packet.
        latest_data = latest_telemetry_packet;
    }

    uint32_t telem_interval = 200;
    bool use_power_save = false;

    if (latest_data.fsm_state == 0 || latest_data.fsm_state == 7) {
        telem_interval = 5000; 
        use_power_save = true;
    }

    if (millis() - last_telem_ms > telem_interval) {
        if (use_power_save) {
            telemetry_set_normal();
            delay(10);             
            telemetry_task(&latest_data);
            delay(100); 
            telemetry_set_sleep();
        } else {
            telemetry_task(&latest_data);
        }
        last_telem_ms = millis();
    }
}