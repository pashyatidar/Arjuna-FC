#pragma once
#include <Arduino.h>
#include <hardware/sync.h>
#include "flight_data.h"
#include "config.h"

/**
 * @file buffer_manager.h
 * @brief Lock-protected ring buffer between ISR and background logging.
 */

/** @brief Fixed-size SPSC ring buffer for ISR-safe producer/consumer. */
template <typename T, uint16_t Size>
class RingBuffer {
private:
    T buffer[Size];
    volatile uint16_t head;
    volatile uint16_t tail;

public:
    void init() {
        head = 0;
        tail = 0;
    }

    /** @brief Push item. @return false if full. */
    bool push(const T& item) {
        uint16_t next = (head + 1) % Size;
        if (next == tail) return false;

        buffer[head] = item;
        __dmb();
        head = next;
        return true;
    }

    /** @brief Pop item. @return false if empty. */
    bool pop(T& item) {
        if (head == tail) return false;

        item = buffer[tail];
        __dmb();
        tail = (tail + 1) % Size;
        return true;
    }

    bool isEmpty() const {
        return head == tail;
    }

    /** @brief Read most recently pushed item without removing it. */
    bool peekLast(T& item) const {
        if (head == tail) return false;
        uint16_t idx = (head == 0) ? Size - 1 : head - 1;
        item = buffer[idx];
        return true;
    }
};

extern RingBuffer<RocketState, SD_BUFFER_SIZE> sd_buffer;
extern volatile GpsState latest_gps;
extern spin_lock_t* gps_spinlock;

/** @brief Initialize spinlocks and GPS snapshot. */
void buffer_manager_init();

/** @brief Push telemetry from ISR (thread-safe). */
void buffer_push_state(const RocketState& state);

/** @brief Pop telemetry on core 1 (thread-safe). @return false if empty. */
bool buffer_pop_state(RocketState& state);
