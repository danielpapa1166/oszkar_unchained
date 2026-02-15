/*
 * oszkar_current_measurement.c
 *
 *  Created on: Mar 21, 2024
 *      Author: papad
 */

#include "oszkar_current_measurement.h"
#include "oszkar_movmean_filter.h"


#define ADC_RESOLUTION				(4096 - 1) // 12 bit ADC, 2^12
#define ADC_REFERENCE_VOLTAGE		((float)3.3) // volt

#define CONV_RAW_U32_ADC_DATA_TO_VOLTAGE_f(val_u32) 		( ( (float) val_u32 ) / ( (float)ADC_RESOLUTION ) * ADC_REFERENCE_VOLTAGE )


static ADC_HandleTypeDef * m_current_meas_A_adc_hdl_sp = NULL;
static ADC_HandleTypeDef * m_current_meas_B_adc_hdl_sp = NULL;


static uint32_t m_adc_A_raw_measurement_u32 = 0;
static uint32_t m_adc_B_raw_measurement_u32 = 0;

static float m_adc_A_measurement_result_f = 0.0f;
static float m_adc_B_measurement_result_f = 0.0f;

static move_average_filter_st m_adc_A_filter_st = {0};
static move_average_filter_st m_adc_B_filter_st = {0};


static uint8_t m_start_meas_flag = 0; // this flag is raise from timer interrupts to start the measurement


// init function
void curr_meas_init(
		ADC_HandleTypeDef * const f_adc_1,
		ADC_HandleTypeDef * const f_adc_2) {

	m_current_meas_A_adc_hdl_sp = f_adc_1;
	m_current_meas_B_adc_hdl_sp = f_adc_2;
}


// this function is called from the main loop to check for a new measurement
void curr_meas_start(void) {
	// check for timer interrupt flag:
	if(m_start_meas_flag != 1) {
		// the flag is not raised:
		return; // do nothing
	}

	// flag raised: clear the flag:
	m_start_meas_flag = 0;

	// calculate the result of the last measurement:
	m_adc_A_measurement_result_f = CONV_RAW_U32_ADC_DATA_TO_VOLTAGE_f(m_adc_A_raw_measurement_u32); // ((float)m_adc_A_raw_measurement_u32);
	m_adc_B_measurement_result_f = CONV_RAW_U32_ADC_DATA_TO_VOLTAGE_f(m_adc_B_raw_measurement_u32); // ((float)m_adc_B_raw_measurement_u32);

	// execute movemean filter:
	movmean_filter_update(&m_adc_A_filter_st, m_adc_A_measurement_result_f);
	movmean_filter_update(&m_adc_B_filter_st, m_adc_B_measurement_result_f);

	HAL_ADC_Start_IT(m_current_meas_A_adc_hdl_sp);
	HAL_ADC_Start_IT(m_current_meas_B_adc_hdl_sp);
}


// this function gives back the results of either the last measurement or the filtered data:
void curr_meas_get_data(float * const f_adc_A_res_fp, float * const f_adc_B_res_fp) {
	* f_adc_A_res_fp = m_adc_A_filter_st.data_f;
	* f_adc_B_res_fp = m_adc_B_filter_st.data_f;
}


// this function is called from the ADC complete interrupt:
void curr_meas_adc_intr_hdl(ADC_HandleTypeDef * const f_adc_intr_sp) {
	// check for ADC A data:
	if(f_adc_intr_sp == m_current_meas_A_adc_hdl_sp) {
		m_adc_A_raw_measurement_u32 = HAL_ADC_GetValue(m_current_meas_A_adc_hdl_sp);
	}
	// check for ADC B data:
	else if(f_adc_intr_sp == m_current_meas_B_adc_hdl_sp) {
		m_adc_B_raw_measurement_u32 = HAL_ADC_GetValue(m_current_meas_B_adc_hdl_sp);
	}


}


// this is called from the timer interrupt handler:
void curr_meas_raise_start_flag(void) {
	m_start_meas_flag = 1;
}
