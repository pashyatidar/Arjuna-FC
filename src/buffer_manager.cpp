#include "flight_data.h"
#include "buffer_manager.h"

// =========================================================
// GLOBAL SHARED RESOURCES
// =========================================================

// 1. THE DATA PIPE (Core 0 -> Core 1)
// Stores the unified RocketState packet (Raw + Math)
RingBuffer<RocketState, SD_BUFFER_SIZE> sd_buffer;

// 2. THE GPS BILLBOARD (Shared Access)
// Stores the latest parsed UBX fix
volatile GpsState latest_gps;

// 3. THE GPS LOCK (Hardware Spinlock)
// Prevents Core 1 from reading "Torn" GPS data while Core 0 writes it
spin_lock_t* gps_spinlock;