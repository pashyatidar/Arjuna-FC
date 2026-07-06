#pragma once
#include <stdint.h>
#include <Arduino.h>

/**
 * @file dma_manager.h
 * @brief DMA-captured pitot pressure ADC sampling.
 */

#define DMA_ADC_BUFFER_SIZE 8

extern uint16_t dma_adc_buffer[DMA_ADC_BUFFER_SIZE];

/** @brief Start continuous ADC DMA capture on pitot channel. */
void dma_adc_init();

/** @brief Return averaged latest ADC samples. */
uint16_t dma_adc_get_latest_average();
