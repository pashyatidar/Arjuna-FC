#include "flight_core.h"
#include "state_machine.h"
#include "sensors.h" // Needed for the calibration read calls

void FlightCore::begin(int servo_pin) {
    sys.begin();
    airbrakeServo.attach(servo_pin);
    airbrakeServo.write(0); // Start Closed
}

void FlightCore::calibrateGroundPressure(int samples) {
    float p_sum = 0;
    float t_sum = 0;
    
    // Simple average calibration
    for(int i=0; i<samples; i++) {
        float p, t;
        read_dps368_data(&p, &t); // Hardware call
        p_sum += p;
        t_sum += t;
        delay(10);
    }
    
    if (samples > 0) {
        ground_pressure_pa = p_sum / samples;
        ground_temp_k = Physics::celsius_to_kelvin(t_sum / samples);
    }
}

RocketState FlightCore::update(float dt, 
                               float ax, float ay, float az, 
                               float gx, float gy, float gz,
                               float mx, float my, float mz,
                               float pressure_pa, float temp_c,
                               float pitot_pa,
                               const GpsState& gps_now) 
{
    // 1. Math: Orientation (Body -> Earth)
    // Convert m/s^2 to Gs for Madgwick
    float ax_g = Physics::ms2_to_g(ax);
    float ay_g = Physics::ms2_to_g(ay);
    float az_g = Physics::ms2_to_g(az);

    // Run Filter (Inputs: deg/s, Gs, seconds)
    attitude.update(gx, gy, gz, ax_g, ay_g, az_g, dt);
    
    // Compute True Vertical (Gravity Removed)
    attitude.computeTrueVertical(ax_g, ay_g, az_g);
    float true_acc_z = attitude.lin_acc_z; // m/s^2

    // 2. Math: Altitude & Environment
    float current_alt_m = Physics::altitude_from_pressure(pressure_pa, ground_pressure_pa, ground_temp_k);
    float current_temp_k = Physics::celsius_to_kelvin(temp_c);

    // 3. Math: Compressible Airspeed (Saint-Venant)
    speed_of_sound = Physics::calculate_speed_of_sound(current_temp_k);
    mach_number    = Physics::calculate_mach(pitot_pa, pressure_pa);
    airspeed_tas   = Physics::calculate_tas(mach_number, speed_of_sound);

    // 4. Control System
    // Feed the EKF with "True Vertical" accel
    int fsm_state = get_current_state();
    sys.update(true_acc_z, current_alt_m, dt, fsm_state);

    // 5. Actuation
    // Map 0.0-1.0 to Servo Angle (0-90)
    int servo_angle = (int)(sys.servo_cmd * 90.0f);
    airbrakeServo.write(servo_angle);

    // 6. Packet Population
    RocketState state;
    state.timestamp_ms = millis();
    state.fsm_state    = (uint8_t)fsm_state;

    // Filtered Control Data
    state.altitude           = sys.estimated_h;      
    state.velocity           = sys.estimated_v;      
    state.acc_z_earth_frame  = true_acc_z;
    state.airbrake_extension = sys.servo_cmd;        

    // New Physics Data
    // Note: You should ideally add these fields to RocketState in flight_data.h
    state.mach_number = mach_number;
    state.airspeed_tas = airspeed_tas;

    // Raw Sensors
    state.ax_body = ax; state.ay_body = ay; state.az_body = az;
    state.gx_deg = gx;  state.gy_deg = gy;  state.gz_deg = gz;
    state.mx_ut = mx;   state.my_ut = my;   state.mz_ut = mz;
    
    // Environmental
    state.pressure_pa      = pressure_pa;
    state.temp_c           = temp_c;
    state.diff_pressure_pa = pitot_pa;

    // GPS
    state.gps_lat  = gps_now.lat;
    state.gps_lon  = gps_now.lon;
    state.gps_alt  = (float)gps_now.alt_msl / 1000.0f; 
    state.gps_iTOW = gps_now.iTOW;
    state.gps_sats = gps_now.num_sats;
    state.gps_fix  = gps_now.fix_type;

    // Orientation
    state.tilt_angle_deg = attitude.pitch; 

    return state;
}