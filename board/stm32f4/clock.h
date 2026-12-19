#ifndef BOARD_STM32F4_CLOCK_H
#define BOARD_STM32F4_CLOCK_H

void clock_init(void) {
  // enable external oscillator
  register_set_bits(&(RCC->CR), RCC_CR_HSEON);
  while ((RCC->CR & RCC_CR_HSERDY) == 0U);

  // divide things
  // AHB = 96MHz
  // APB1 = 48MHz
  // APB2 = 48MHz
  register_set(&(RCC->CFGR), RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE2_DIV2 | RCC_CFGR_PPRE1_DIV2, 0xFF7FFCF3U);

  // 16MHz crystal
  // PLLM: 8
  // PLLN: 96
  // PLLP: 2
  // PLLQ: 4
  // P output: 96MHz
  // Q output: 48MHz
  register_set(&(RCC->PLLCFGR), RCC_PLLCFGR_PLLQ_2 | RCC_PLLCFGR_PLLM_3 | RCC_PLLCFGR_PLLN_6 | RCC_PLLCFGR_PLLN_5 | RCC_PLLCFGR_PLLSRC_HSE, 0x7F437FFFU);

  // start PLL
  register_set_bits(&(RCC->CR), RCC_CR_PLLON);
  while ((RCC->CR & RCC_CR_PLLRDY) == 0U);

  // Configure Flash prefetch, Instruction cache, Data cache and wait state
  // *** without this, it breaks ***
  register_set(&(FLASH->ACR), FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_5WS, 0x1F0FU);

  // switch to PLL
  register_set_bits(&(RCC->CFGR), RCC_CFGR_SW_PLL);
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);

  // *** running on PLL ***
}

// Same idea as CLK_SM_3 on the H7: capture every 8th edge of the 32kHz LSI on the HSE derived timer clock.
// The bxCAN RX FIFO is only 3 deep, so unlike the H7 this waits in the main loop and not in the tick interrupt.
// The LSI is 17 to 47kHz over temperature and parts (DS11139), so only gross errors can be caught.
#define LSI_COUNTS_MIN ((APB1_TIMER_FREQ * 8000U) / 50U)
#define LSI_COUNTS_MAX ((APB1_TIMER_FREQ * 8000U) / 16U)
#define LSI_CAPTURE_ATTEMPTS 4U

static volatile bool clock_check_requested = false;
static volatile bool clock_check_done = false;
static volatile uint32_t clock_check_counts = 0U;

void clock_check_init(void) {
  register_set_bits(&(RCC->CSR), RCC_CSR_LSION);
  register_set(&(CLOCK_CHECK_TIMER->OR), TIM_OR_TI4_RMP_0, TIM_OR_TI4_RMP);
  register_set(&(CLOCK_CHECK_TIMER->CCMR2), TIM_CCMR2_CC4S_0 | TIM_CCMR2_IC4PSC_1 | TIM_CCMR2_IC4PSC_0, 0xFF00U);
  register_set(&(CLOCK_CHECK_TIMER->CCER), TIM_CCER_CC4E, 0xF000U);
  register_set(&(CLOCK_CHECK_TIMER->PSC), 0U, 0xFFFFU);
  register_set(&(CLOCK_CHECK_TIMER->ARR), 0xFFFFFFFFU, 0xFFFFFFFFU);
  register_set(&(CLOCK_CHECK_TIMER->CR1), TIM_CR1_CEN, 0x3FU);
}

// waits for the next capture, an LSI/8 period is 170 to 470us
static bool lsi_capture(uint32_t *count) {
  uint32_t ts = microsecond_timer_get();
  bool captured = false;
  while (!captured && (get_ts_elapsed(microsecond_timer_get(), ts) < 2000U)) {
    captured = (CLOCK_CHECK_TIMER->SR & TIM_SR_CC4IF) != 0U;
  }
  *count = CLOCK_CHECK_TIMER->CCR4;
  return captured;
}

// called from the main loop, interrupts can make it miss a capture, which sets CC4OF
void clock_check_measure(void) {
  if (clock_check_requested) {
    uint32_t counts = 0U;
    bool valid = false;
    bool stopped = false;
    for (uint8_t i = 0U; (i < LSI_CAPTURE_ATTEMPTS) && !valid && !stopped; i++) {
      uint32_t start = 0U;
      uint32_t end = 0U;
      CLOCK_CHECK_TIMER->SR = 0U;
      stopped = !lsi_capture(&start) || !lsi_capture(&end);
      valid = !stopped && ((CLOCK_CHECK_TIMER->SR & TIM_SR_CC4OF) == 0U);
      counts = end - start;
    }
    if (valid || stopped) {
      clock_check_counts = stopped ? 0U : counts;
      clock_check_done = true;
    }
    clock_check_requested = false;
  }
}

// called at 1Hz
void clock_check(void) {
  if (clock_check_done) {
    clock_check_done = false;
    if ((clock_check_counts <= LSI_COUNTS_MIN) || (clock_check_counts >= LSI_COUNTS_MAX)) {
      fault_occurred_value(FAULT_CLOCK, clock_check_counts);
    }
  }
  clock_check_requested = true;
}

#endif  // BOARD_STM32F4_CLOCK_H
