/*
 * oszkar_calc_time.c
 *
 *  Created on: 2024. márc. 7.
 *      Author: papad
 */

#include "stm32l4xx_hal.h"
#include "oszkar_calc_time.h"
#include "main.h"

static uint32_t m_clk_freq_u32 = 0;
static uint32_t t_begin = 0;
static uint32_t t_end = 0;

void calc_time_init(void) {

	// enable cycle counter for runtime measurement
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	// get processor clock frequency:
	m_clk_freq_u32 = HAL_RCC_GetSysClockFreq();
}


float calc_time_GetTimeMS(uint32_t t_begin, uint32_t t_end) {
	if(m_clk_freq_u32 == 0) {
		return 0.0f;
	}

	unsigned long diff = t_end - t_begin;
	return ((float)diff / (float)m_clk_freq_u32) * 1000; // [ms]

}

float calc_time_conv_proc_tick_to_MS(uint32_t f_proc_tick_diff) {
	return ((float)f_proc_tick_diff / (float)m_clk_freq_u32) * 1000; // [ms]
}


uint32_t calc_time_get_current_tick(void) {
	return DWT->CYCCNT;
}

void calc_time_Delay(float f_delay_in_ms_f) {

	uint32_t t_begin = calc_time_get_current_tick();
	volatile uint8_t timer_running_flag = 1;

	while (timer_running_flag) {
		uint32_t t_end = calc_time_get_current_tick();
		if(calc_time_GetTimeMS(t_begin, t_end) > f_delay_in_ms_f) {
			timer_running_flag = 0;
		}
	}
}




