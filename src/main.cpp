#include <Arduino.h>
#include <hardware/adc.h>
#include <hardware/watchdog.h>
#include <pico/stdlib.h>
#include <string.h> 

#include "config.h"
#include "flight_data.h"
#include "buffer_manager.h"
#include "sensors.h"
#include "gps.h"
#include "sd_logger.h"
#include "telemetry.h"
#include "state_machine.h"
#include "dma_manager.h"

// Globals
int gps_spinlock_id; 

bool flight_control_isr(struct repeating_timer *t) {
    static int mag_counter = 0;
    
    RocketState state;
    state.timestamp_ms = millis();
    
    // Read IMU
    int16_t ax, ay, az, gx, gy, gz;
    read_imu_fast(&ax, &ay, &az, &gx, &gy, &gz);
    state.accel_x = ax; state.accel_y = ay; state.accel_z = az;
    state.gyro_x = gx;  state.gyro_y = gy;  state.gyro_z = gz;
    
    // Read ADC
    uint16_t raw_adc = dma_adc_get_latest_average();
    float voltage = raw_adc * (3.3f / 4095.0f);
    state.diff_pressure = (voltage - WURTH_OFFSET_V) * WURTH_SCALE_PA_V;

    // Read Baro
    state.pressure = read_baro_pressure();

    // Read Mag
    mag_counter++;
    if (mag_counter >= 5) {
        int16_t mx, my, mz;
        read_mag(&mx, &my, &mz);
        state.mag_x = mx; state.mag_y = my; state.mag_z = mz;
        mag_counter = 0;
    } else {
        state.mag_x = 0; state.mag_y = 0; state.mag_z = 0;
    }

    // GPS Snapshot
    GpsState gps_now;
    uint32_t irq = spin_lock_blocking(gps_spinlock);
    memcpy(&gps_now, (void*)&latest_gps, sizeof(GpsState));
    spin_unlock(gps_spinlock, irq);

    // Math
    static float est_alt = 0;
    static float est_vel = 0;
    float dt = 1.0f / 150.0f;
    float az_ms2 = (state.accel_z / 100.0f); 
    
    if (abs(az_ms2) > 2.0f) { 
        est_vel += (az_ms2 - 9.81f) * dt;
    }
    est_alt += est_vel * dt;

    state.kalman_alt = est_alt;
    state.kalman_vel = est_vel;
    state.kalman_accel = az_ms2;
    state.apogee_pred = est_alt; 

    // State Machine
    state_machine_update(&state);
    state.fsm_state = get_current_state();

    // Buffer Push
    sd_buffer.push(state);

    return true; 
}

void loop() {
    gps_ubx_task(); 
    watchdog_update();
}

void setup() {   
    dma_adc_init();
    adc_gpio_init(ADC_DIFFPRESS_PIN);
    adc_select_input(0); 
    
    gps_spinlock_id = spin_lock_claim_unused(true);
    gps_spinlock = spin_lock_init(gps_spinlock_id);
    sd_buffer.init();
    
    sensors_init();
    gps_init();
    state_machine_init();
    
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