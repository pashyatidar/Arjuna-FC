#ifndef SENSORS_H
#define SENSORS_H

#include <stdint.h>
#include <Arduino.h>

// =========================================================
// INITIALIZATION
// =========================================================
bool sensors_init();

// =========================================================
// DIRECT READ FUNCTIONS (Called from Core 0 ISR)
// =========================================================

// FAST IMU READ (Accel & Gyro)
void read_imu_fast(int16_t* ax, int16_t* ay, int16_t* az, 
                   int16_t* gx, int16_t* gy, int16_t* gz);

// MAGNETOMETER READ
void read_mag(int16_t* mx, int16_t* my, int16_t* mz);

// BAROMETER READ (Returns Pressure in Pascals)
void read_dps368_data(float* pressure_pa, float* temp_celsius);

// =========================================================
// POWER MANAGEMENT
// =========================================================
void lsm9ds1_set_low_power();
void lsm9ds1_set_full_power();

#endif // SENSORS_H