#include "telemetry.h"
#include "config.h"
#include "buffer_manager.h"
#include <Arduino.h>
#include <LoRa.h>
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

// THE NEW TASK: Sends the entire RocketState (Filtered + Raw + GPS)
void telemetry_task(RocketState* state) {
    if (state == nullptr) return;
    LoRa.beginPacket();
    LoRa.write((uint8_t*)state, sizeof(RocketState));
    LoRa.endPacket();
}