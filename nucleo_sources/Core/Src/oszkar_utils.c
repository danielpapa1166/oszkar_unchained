/*
 * oszkar_utils.c
 *
 *  Created on: 2024. ápr. 12.
 *      Author: papad
 */


#include <math.h>
#include "oszkar_utils.h"


// this funciton maps the input angle [degrees] to the range of (-180 ... +180)
float util_angle_map_180(float f_input_angle_deg_f) {
	return UTIL_RAD_TO_DEG_f(
			atan2f(
			sinf(UTIL_DEG_TO_RAD_f(f_input_angle_deg_f)),
			cosf(UTIL_DEG_TO_RAD_f(f_input_angle_deg_f)))
			);
}
