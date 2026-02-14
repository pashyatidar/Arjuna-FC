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

#define PIN_SERVO 2

float GROUND_P_PA = 101325.0f;
float GROUND_T_K  = 310.5f;    

int gps_spinlock_id;
ControlSystem sys;         
Servo airbrakeServo; 
RocketState latest_telemetry_packet;      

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
    static float ax = 0, ay = 0, az = 0;
    static float gx = 0, gy = 0, gz = 0;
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
    float mx = (float)mx_raw * 0.01f;
    float my = (float)my_raw * 0.01f;
    float mz = (float)mz_raw * 0.01f;

    uint16_t raw_adc = dma_adc_get_latest_average();
    float voltage = raw_adc * (3.3f / 4095.0f);
    float pitot_pa = (voltage - MPX_OFFSET_V) * MPX_SCALE_FACTOR;
    if (pitot_pa < 0) pitot_pa = 0;

    GpsState gps_now;
    uint32_t irq = spin_lock_blocking(gps_spinlock);
    memcpy(&gps_now, (void*)&latest_gps, sizeof(GpsState));
    spin_unlock(gps_spinlock, irq);

    float dt = 1.0f / 150.0f; 

    float current_alt_m = altitude_from_pressure(last_p_pa, GROUND_P_PA, GROUND_T_K);
    
    int fsm_state = get_current_state();
    sys.update(az, current_alt_m, dt, fsm_state);

    int servo_angle = (int)(sys.servo_cmd * 90.0f); 
    airbrakeServo.write(servo_angle);

    RocketState state;
    state.timestamp_ms = millis();
    state.fsm_state    = (uint8_t)fsm_state;

    state.altitude           = sys.estimated_h;      
    state.velocity           = sys.estimated_v;      
    state.accel_filtered_z   = sys.estimated_az;
    state.airbrake_extension = sys.servo_cmd;        

    state.ax = ax; state.ay = ay; state.az = az;
    state.gx = gx; state.gy = gy; state.gz = gz;
    state.mx = mx; state.my = my; state.mz = mz;
    
    state.pressure_pa      = last_p_pa;
    state.temp_c           = last_t_c;
    state.diff_pressure_pa = pitot_pa;

    state.gps_lat  = gps_now.lat;
    state.gps_lon  = gps_now.lon;
    state.gps_alt  = (float)gps_now.alt_msl / 1000.0f; 
    state.gps_iTOW = gps_now.iTOW;
    state.gps_sats = gps_now.num_sats;
    state.gps_fix  = gps_now.fix_type;

    state_machine_update(&state);
    buffer_push_state(state);
    return true; 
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
    add_repeating_timer_us(6666, flight_control_isr, NULL, &timer);
}

void loop() {
    gps_ubx_task(); 
    watchdog_update();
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
    while (buffer_pop_state(queue_item)) { 
        sd_log_data(&queue_item);
        latest_data = queue_item;
        has_new_data = true;
    }
    
    if (!has_new_data) {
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