#ifndef BOARD_STM32F4_LLADC_H
#define BOARD_STM32F4_LLADC_H

#include "lladc_declarations.h"

void adc_init(ADC_TypeDef *adc) {
  register_set(&(ADC->CCR), ADC_CCR_TSVREFE | ADC_CCR_VBATE, 0xC30000U);
  register_set(&(adc->CR2), ADC_CR2_ADON, 0xFF7F0F03U);
}

static uint16_t adc_get_raw(const adc_signal_t *signal) {
  // sample time
  if (signal->channel < 10U) {
    signal->adc->SMPR2 = ((uint32_t) signal->sample_time << (signal->channel * 3U));
  } else {
    signal->adc->SMPR1 = ((uint32_t) signal->sample_time << ((signal->channel - 10U) * 3U));
  }

  // select channel
  signal->adc->JSQR = ((uint32_t) signal->channel << 15U);

  // start conversion
  signal->adc->SR &= ~(ADC_SR_JEOC);
  signal->adc->CR2 |= ADC_CR2_JSWSTART;
  // a stuck ADC reads 0
  uint32_t timeout = 10000U;
  while (((signal->adc->SR & ADC_SR_JEOC) == 0U) && (timeout > 0U)) {
    timeout--;
  }

  return (timeout > 0U) ? (uint16_t)signal->adc->JDR1 : 0U;
}

// factory VREFINT reading at 3.3V, DS11139
#define VREFINT_CAL ((const uint16_t *)0x1FFF7A2AU)

// ADC_SM_2: AVDD from VREFINT has to match the board
void adc_check(uint32_t expected_avdd_mV) {
  uint16_t raw_vrefint = adc_get_raw(&(const adc_signal_t) ADC_CHANNEL_DEFAULT(ADC1, 17));
  uint32_t avdd_mV = (raw_vrefint != 0U) ? ((uint32_t) *VREFINT_CAL * 3300U / raw_vrefint) : 0U;
  if ((avdd_mV <= ((expected_avdd_mV * 9U) / 10U)) || (avdd_mV >= ((expected_avdd_mV * 11U) / 10U))) {
    fault_occurred_value(FAULT_ADC, avdd_mV);
  }
}

uint16_t adc_get_mV(const adc_signal_t *signal) {
  return (adc_get_raw(signal) * current_board->avdd_mV) / 4095U;
}

#endif  // BOARD_STM32F4_LLADC_H
