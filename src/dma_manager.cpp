#include "dma_manager.h"
#include "config.h"
#include <hardware/adc.h>
#include <hardware/dma.h>

// Aligned buffer for DMA
uint16_t dma_adc_buffer[DMA_ADC_BUFFER_SIZE] __attribute__((aligned(16)));

static int dma_chan;

void dma_adc_init() {
    // 1. Initialize ADC Hardware
    adc_init();
    adc_gpio_init(ADC_DIFFPRESS_PIN);
    adc_select_input(ADC_CHANNEL_PDUS); // Channel 0 for GPIO 26
    
    // Enable ADC FIFO
    adc_fifo_setup(
        true,    // Write each completed conversion to the sample FIFO
        true,    // Enable DMA data request (DREQ)
        1,       // DREQ (and IRQ) asserted when at least 1 sample present
        false,   // We won't check the error bit
        false    // Keep full 12-bit resolution
    );
    
    // Set ADC clock divisor (48MHz / 9600 = 500ksps)
    // We can go slower to reduce noise, e.g., 96000
    adc_set_clkdiv(9600); 

    // 2. Initialize DMA
    dma_chan = dma_claim_unused_channel(true);
    dma_channel_config cfg = dma_channel_get_default_config(dma_chan);

    // Reading from constant address (ADC FIFO)
    channel_config_set_read_increment(&cfg, false);
    // Writing to incrementing address (Buffer)
    channel_config_set_write_increment(&cfg, true);
    // Wrap the write address after the buffer size (Circular Buffer)
    channel_config_set_ring(&cfg, true, 4); // 1 << 4 = 16 bytes = 8 x uint16_t
    // Transfer 16-bit words
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
    // Pace transfers based on ADC availability
    channel_config_set_dreq(&cfg, DREQ_ADC);

    dma_channel_configure(
        dma_chan,
        &cfg,
        dma_adc_buffer,    // Destination
        &adc_hw->fifo,     // Source
        -1,                // Infinite transfers
        true               // Start immediately
    );

    // 3. Start Free-Running ADC
    adc_run(true);
}

uint16_t dma_adc_get_latest_average() {
    // Sum the buffer for a moving average
    uint32_t sum = 0;
    for (int i = 0; i < DMA_ADC_BUFFER_SIZE; i++) {
        sum += dma_adc_buffer[i];
    }
    return (uint16_t)(sum / DMA_ADC_BUFFER_SIZE);
}