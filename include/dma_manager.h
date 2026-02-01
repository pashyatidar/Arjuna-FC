#ifndef DMA_MANAGER_H
#define DMA_MANAGER_H

#include <stdint.h>
#include <Arduino.h>

// Buffer size for averaging (Power of 2 is faster for division)
#define DMA_ADC_BUFFER_SIZE 8 

// The buffer that DMA writes into (Circularly)
extern uint16_t dma_adc_buffer[DMA_ADC_BUFFER_SIZE];

// Initialization function
void dma_adc_init();

// Helper to get the latest averaged value (Instant read)
uint16_t dma_adc_get_latest_average();

#endif // DMA_MANAGER_H