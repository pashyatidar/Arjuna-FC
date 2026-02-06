#include "sensors.h"
#include "config.h"
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_LSM9DS1.h>
#include <Adafruit_DPS310.h>

// =========================================================
// GLOBAL OBJECTS
// =========================================================
static Adafruit_LSM9DS1 lsm = Adafruit_LSM9DS1();
static Adafruit_DPS310 dps;

static bool lsm_ready = false;
static bool dps_ready = false;

// Calibration
static float gyro_bias_x = 0, gyro_bias_y = 0, gyro_bias_z = 0;

// LSM9DS1 Registers for Power Management
#define LSM9DS1_XG_MEMS_ADDRESS     0x6A
#define LSM9DS1_REGISTER_CTRL_REG1_G 0x10 // Gyro Control
#define LSM9DS1_REGISTER_CTRL_REG6_XL 0x20 // Accel Control

// =========================================================
// INITIALIZATION
// =========================================================
bool sensors_init() {
    bool success = true;
    DEBUG_PRINTLN("[SENSORS] Initializing...");

    // 1. IMU (I2C)
    Wire.setSDA(I2C0_SDA_PIN);
    Wire.setSCL(I2C0_SCL_PIN);
    Wire.begin();
    Wire.setClock(I2C0_FREQ_HZ); 

    if (lsm.begin()) {
        lsm.setupAccel(Adafruit_LSM9DS1::LSM9DS1_ACCELRANGE_16G);
        lsm.setupGyro(Adafruit_LSM9DS1::LSM9DS1_GYROSCALE_2000DPS);
        lsm.setupMag(Adafruit_LSM9DS1::LSM9DS1_MAGGAIN_16GAUSS);
        lsm_ready = true;
        DEBUG_PRINTLN("  - IMU: OK");
    } else {
        DEBUG_PRINTLN("  - IMU: FAILED");
        success = false;
    }

    // 2. BAROMETER (SPI)
    SPI.setRX(SPI0_MISO_PIN);
    SPI.setTX(SPI0_MOSI_PIN);
    SPI.setSCK(SPI0_SCK_PIN);
    SPI.begin();

    if (dps.begin_SPI(SPI0_CS_PIN, &SPI)) {
        dps.configurePressure(DPS310_64HZ, DPS310_64SAMPLES);
        dps.configureTemperature(DPS310_64HZ, DPS310_64SAMPLES);
        dps_ready = true;
        DEBUG_PRINTLN("  - BARO: OK");
    } else {
        DEBUG_PRINTLN("  - BARO: FAILED");
        success = false;
    }

    // 3. CALIBRATION
    if (lsm_ready) {
        DEBUG_PRINT("  - Calibrating Gyro... ");
        float gx_sum = 0, gy_sum = 0, gz_sum = 0;
        for (int i = 0; i < 50; i++) {
            lsm.readGyro();
            gx_sum += lsm.gyroData.x;
            gy_sum += lsm.gyroData.y;
            gz_sum += lsm.gyroData.z;
            delay(5);
        }
        gyro_bias_x = gx_sum / 50.0f;
        gyro_bias_y = gy_sum / 50.0f;
        gyro_bias_z = gz_sum / 50.0f;
        DEBUG_PRINTLN("Done");
    }

    return success;
}

// =========================================================
// FAST READ: IMU (OPTIMIZED)
// =========================================================
void read_imu_fast(int16_t* ax, int16_t* ay, int16_t* az, 
                   int16_t* gx, int16_t* gy, int16_t* gz) {
    if (!lsm_ready) {
        *ax=0; *ay=0; *az=0; *gx=0; *gy=0; *gz=0; return;
    }

    // 1. Read ACCEL (Start at OUT_X_L_XL = 0x28)
    Wire.beginTransmission(LSM9DS1_XG_MEMS_ADDRESS);
    Wire.write(0x28); 
    Wire.endTransmission(false); // Restart
    if (Wire.requestFrom((uint8_t)LSM9DS1_XG_MEMS_ADDRESS, (uint8_t)6) == 6) {
        // FIX: Explicitly read Low then High to enforce order
        uint8_t xlo = Wire.read(); uint8_t xhi = Wire.read();
        uint8_t ylo = Wire.read(); uint8_t yhi = Wire.read();
        uint8_t zlo = Wire.read(); uint8_t zhi = Wire.read();
        
        *ax = (int16_t)(xlo | (xhi << 8));
        *ay = (int16_t)(ylo | (yhi << 8));
        *az = (int16_t)(zlo | (zhi << 8));
    }

    // 2. Read GYRO (Start at OUT_X_L_G = 0x18)
    Wire.beginTransmission(LSM9DS1_XG_MEMS_ADDRESS);
    Wire.write(0x18); 
    Wire.endTransmission(false); 
    if (Wire.requestFrom((uint8_t)LSM9DS1_XG_MEMS_ADDRESS, (uint8_t)6) == 6) {
        uint8_t xlo = Wire.read(); uint8_t xhi = Wire.read();
        uint8_t ylo = Wire.read(); uint8_t yhi = Wire.read();
        uint8_t zlo = Wire.read(); uint8_t zhi = Wire.read();
        
        *gx = (int16_t)(xlo | (xhi << 8));
        *gy = (int16_t)(ylo | (yhi << 8));
        *gz = (int16_t)(zlo | (zhi << 8));
    }
}

void read_mag(int16_t* mx, int16_t* my, int16_t* mz) {
    if (!lsm_ready) { *mx=0; *my=0; *mz=0; return; }
    
    sensors_event_t a, m, g, t;
    lsm.getEvent(&a, &m, &g, &t);
    *mx = (int16_t)(m.magnetic.x * 100.0f);
    *my = (int16_t)(m.magnetic.y * 100.0f);
    *mz = (int16_t)(m.magnetic.z * 100.0f);
}

// =========================================================
// POWER MANAGEMENT
// =========================================================

// Helper to write I2C register
void write_i2c_reg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

void sensors_set_low_power() {
    DEBUG_PRINTLN("[SENSORS] Entering Low Power...");
    
    // 1. LSM9DS1: Set ODR to 10Hz or Power Down
    // Accel: Power Down (0x00) or 10Hz (0x20 in CTRL_REG6_XL)
    // Gyro: Power Down (0x00) or 14.9Hz (0x20 in CTRL_REG1_G)
    if (lsm_ready) {
        // Gyro Power Down (Bits 7-5 = 000)
        write_i2c_reg(LSM9DS1_XG_MEMS_ADDRESS, LSM9DS1_REGISTER_CTRL_REG1_G, 0x00);
        // Accel 10Hz (Bits 7-5 = 001) - Keep Accel alive for launch detect!
        write_i2c_reg(LSM9DS1_XG_MEMS_ADDRESS, LSM9DS1_REGISTER_CTRL_REG6_XL, 0x20);
    }

    // 2. DPS310: Reduce rate to 1Hz
    if (dps_ready) {
        dps.configurePressure(DPS310_1HZ, DPS310_4SAMPLES);
        dps.configureTemperature(DPS310_1HZ, DPS310_4SAMPLES);
    }
}

void sensors_set_flight_mode() {
    DEBUG_PRINTLN("[SENSORS] Entering Flight Mode...");
    
    // 1. LSM9DS1: Restore High Speed
    if (lsm_ready) {
        // Gyro 238Hz (Bits 7-5 = 100), Scale 2000dps (Bits 4-3 = 11) -> 0x98
        write_i2c_reg(LSM9DS1_XG_MEMS_ADDRESS, LSM9DS1_REGISTER_CTRL_REG1_G, 0x98);
        // Accel 238Hz (Bits 7-5 = 100), Scale 16G (Bits 4-3 = 01) -> 0x88
        write_i2c_reg(LSM9DS1_XG_MEMS_ADDRESS, LSM9DS1_REGISTER_CTRL_REG6_XL, 0x88);
    }

    // 2. DPS310: Restore High Speed
    if (dps_ready) {
        dps.configurePressure(DPS310_64HZ, DPS310_16SAMPLES);
        dps.configureTemperature(DPS310_64HZ, DPS310_16SAMPLES);
    }
}

void read_dps368_data(float* pressure_pa, float* temp_celsius) {
    sensors_event_t temp_event, pressure_event;
    
    // Read sensor
    if (dps.pressureAvailable() && dps.temperatureAvailable()) {
        dps.getEvents(&temp_event, &pressure_event);
        
        *pressure_pa = pressure_event.pressure * 100.0f; // hPa -> Pa
        *temp_celsius = temp_event.temperature;
    }
}