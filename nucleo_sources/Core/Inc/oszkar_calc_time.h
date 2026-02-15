/*
 * oszkar_calc_time.h
 *
 *  Created on: 2024. márc. 7.
 *      Author: papad
 */

#ifndef INC_OSZKAR_CALC_TIME_H_
#define INC_OSZKAR_CALC_TIME_H_

void calc_time_init(void);
float calc_time_GetTimeMS(uint32_t t_begin, uint32_t t_end);
float calc_time_conv_proc_tick_to_MS(uint32_t f_proc_tick_diff);
uint32_t calc_time_get_current_tick(void);
void calc_time_Delay(float f_delay_in_ms_f);
#endif /* INC_OSZKAR_CALC_TIME_H_ */
