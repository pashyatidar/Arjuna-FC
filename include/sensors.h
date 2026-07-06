#pragma once
#include <stdint.h>
#include <Arduino.h>

/**
 * @file sensors.h
 * @brief IMU, barometer, and pyro continuity interfaces.
 */

/** @brief Initialize all sensor buses and devices. @return true on success. */
bool sensors_init();

/** @brief Read raw IMU counts (fast path, no scaling). */
void read_imu_fast(int16_t* ax, int16_t* ay, int16_t* az,
                   int16_t* gx, int16_t* gy, int16_t* gz);

/** @brief Read IMU in physical units (m/s², deg/s). */
void read_imu_calibrated(float* ax, float* ay, float* az,
                         float* gx, float* gy, float* gz);

/** @brief Read magnetometer raw counts. */
void read_mag(int16_t* mx, int16_t* my, int16_t* mz);

void write_i2c_reg(uint8_t addr, uint8_t reg, uint8_t val);

/** @brief Reduce sensor sample rates for standby power saving. */
void sensors_set_low_power();

/** @brief Restore full-rate sensor configuration for flight. */
void sensors_set_flight_mode();

/** @brief Read DPS368 baro pressure (Pa) and temperature (°C). */
void read_dps368_data(float* pressure_pa, float* temp_celsius);

/** @brief Initialize pyro continuity ADC channels. */
void continuity_init();

/** @brief Read drogue and main continuity (1 = OK, 0 = open). */
void read_continuity(uint8_t* drogue_status, uint8_t* main_status);
