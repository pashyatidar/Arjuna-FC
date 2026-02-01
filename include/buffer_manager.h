#ifndef BUFFER_MANAGER_H
#define BUFFER_MANAGER_H

#include <Arduino.h>
#include <hardware/sync.h>
#include "flight_data.h"
#include "config.h"

// =========================================================
// GENERIC THREAD-SAFE RING BUFFER (SPSC)
// =========================================================
// Single Producer (Core 0), Single Consumer (Core 1)
template <typename T, uint16_t Size>
class RingBuffer {
private:
    T buffer[Size];
    volatile uint16_t head; // Write index
    volatile uint16_t tail; // Read index

public:
    void init() {
        head = 0;
        tail = 0;
    }

    // PUSH (Called by Core 0)
    bool push(const T& item) {
        uint16_t next = (head + 1) % Size;
        if (next == tail) return false; // Full
        
        buffer[head] = item;
        __dmb(); // Memory Barrier
        head = next;
        return true;
    }

    // POP (Called by Core 1)
    bool pop(T& item) {
        if (head == tail) return false; // Empty
        
        item = buffer[tail];
        __dmb(); // Memory Barrier
        tail = (tail + 1) % Size;
        return true;
    }

    bool isEmpty() const {
        return head == tail;
    }
    
    // Peek at latest written item (Safe-ish for telemetry sampling)
    // Note: This is not strictly thread-safe if buffer wraps exactly while reading,
    // but for 10Hz telemetry vs 150Hz logging, it's acceptable risk for display data.
    bool peekLast(T& item) const {
        if (head == tail) return false;
        uint16_t idx = (head == 0) ? Size - 1 : head - 1;
        item = buffer[idx];
        return true;
    }
};

// =========================================================
// GLOBAL SHARED RESOURCES
// =========================================================

// 1. DATA PIPE (Core 0 -> Core 1)
extern RingBuffer<RocketState, SD_BUFFER_SIZE> sd_buffer;

// 2. GPS BILLBOARD (Shared Atomic)
extern volatile GpsState latest_gps;

// 3. GPS LOCK
extern spin_lock_t* gps_spinlock;

#endif // BUFFER_MANAGER_H