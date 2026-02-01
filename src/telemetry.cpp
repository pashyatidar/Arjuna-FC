#include "telemetry.h"
#include "config.h"
#include "buffer_manager.h"
#include <Arduino.h>

#define LoRaSerial Serial1

static bool telem_ready = false;

bool telemetry_init() {
    DEBUG_PRINT("[TELEM] Init RYLR993... ");
    LoRaSerial.setTX(UART1_TX_PIN);
    LoRaSerial.setRX(UART1_RX_PIN);
    LoRaSerial.begin(UART1_BAUD); 
    
    // Ensure Normal Mode on startup
    delay(100);
    LoRaSerial.println("AT+MODE=0");
    
    telem_ready = true;
    DEBUG_PRINTLN("OK");
    return true;
}

void telemetry_set_sleep() {
    if (!telem_ready) return;
    DEBUG_PRINTLN("[TELEM] Sleeping...");
    // RYLR command for sleep
    LoRaSerial.println("AT+MODE=1");
}

void telemetry_set_normal() {
    if (!telem_ready) return;
    DEBUG_PRINTLN("[TELEM] Waking...");
    // RYLR command for transmission
    LoRaSerial.println("AT+MODE=0");
}

void telemetry_task() {
    if (!telem_ready) return;

    TelemetryPacket pkt;
    pkt.sync = 0xB562;
    
    // Get Data
    RocketState state;
    if (sd_buffer.peekLast(state)) {
        pkt.state   = state.fsm_state;
        pkt.accel_z = state.accel_z;
        pkt.alt     = state.kalman_alt;
        pkt.vel     = state.kalman_vel;
    } else {
        pkt.state = 0; pkt.alt = 0; pkt.vel = 0; pkt.accel_z = 0;
    }

    GpsState gps;
    uint32_t irq = spin_lock_blocking(gps_spinlock);
    memcpy(&gps, (void*)&latest_gps, sizeof(GpsState));
    spin_unlock(gps_spinlock, irq);

    pkt.lat = gps.lat;
    pkt.lon = gps.lon;

    // Checksum
    pkt.checksum = 0;
    uint8_t* ptr = (uint8_t*)&pkt;
    for (size_t i = 0; i < sizeof(TelemetryPacket) - 1; i++) {
        pkt.checksum ^= ptr[i];
    }

    // Send
    LoRaSerial.write((uint8_t*)&pkt, sizeof(TelemetryPacket));
}