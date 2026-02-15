/*
 * oszkar_movmean_filter.h
 *
 *  Created on: Mar 21, 2024
 *      Author: papad
 */

#ifndef INC_OSZKAR_MOVMEAN_FILTER_H_
#define INC_OSZKAR_MOVMEAN_FILTER_H_

#include "main.h"
#include <stdint.h>

#define MOVMEAN_FILTER_BUFFER_SIZE		((uint8_t)6)


typedef struct move_average_filter {
	float buffer_fp[MOVMEAN_FILTER_BUFFER_SIZE];
	uint8_t counter_u8;
	float data_f;
}move_average_filter_st;

void movmean_filter_update(
		move_average_filter_st * const f_filter_struct_sp,
		float f_new_data_sample_f);

#endif /* INC_OSZKAR_MOVMEAN_FILTER_H_ */
