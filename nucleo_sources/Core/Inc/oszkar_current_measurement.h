/*
 * oszkar_current_measurement.h
 *
 *  Created on: Mar 21, 2024
 *      Author: papad
 */

#ifndef INC_OSZKAR_CURRENT_MEASUREMENT_H_
#define INC_OSZKAR_CURRENT_MEASUREMENT_H_

#include "main.h"


void curr_meas_init				(ADC_HandleTypeDef * const f_adc_1, ADC_HandleTypeDef * const f_adc_2);
void curr_meas_start			(void);
void curr_meas_get_data			(float * const f_adc_A_res_fp, float * const f_adc_B_res_fp);
void curr_meas_adc_intr_hdl		(ADC_HandleTypeDef * const f_adc_intr_sp);
void curr_meas_raise_start_flag	(void);


#endif /* INC_OSZKAR_CURRENT_MEASUREMENT_H_ */
