/*
 * oszkar_movmean_filter.c
 *
 *  Created on: Mar 21, 2024
 *      Author: papad
 */


#include "oszkar_movmean_filter.h"



void movmean_filter_update(
		move_average_filter_st * const f_filter_struct_sp,
		float f_new_data_sample_f) {


	if(f_filter_struct_sp->counter_u8 >= MOVMEAN_FILTER_BUFFER_SIZE) {
		// counter overrun, set back to zero:
		f_filter_struct_sp->counter_u8 = 0;
	}

	// set the new data into the buffer:
	f_filter_struct_sp->buffer_fp[f_filter_struct_sp->counter_u8] = f_new_data_sample_f;

	// increase the counter:
	f_filter_struct_sp->counter_u8++;

	// calculate the average of the buffer:
	float l_lump_sum_f = 0;
	for (uint8_t i = 0; i < MOVMEAN_FILTER_BUFFER_SIZE; i ++) {
		l_lump_sum_f += f_filter_struct_sp->buffer_fp[i];
	}

	// divide by the number of samples:
	l_lump_sum_f /= ((float)MOVMEAN_FILTER_BUFFER_SIZE);

	f_filter_struct_sp->data_f = l_lump_sum_f;

}
