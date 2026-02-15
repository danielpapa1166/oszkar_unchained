/*
 * oszkar_utils.h
 *
 *  Created on: 2024. ápr. 12.
 *      Author: papad
 */

#ifndef INC_OSZKAR_UTILS_H_
#define INC_OSZKAR_UTILS_H_

#include <math.h>
#include <stdint.h>

#define UTIL_RAD_TO_DEG_f(angle_rad)	((float) angle_rad * 180.0f / M_PI )
#define UTIL_DEG_TO_RAD_f(angle_deg)	((float) angle_deg / 180.0f * M_PI )

#define UTIL_SIGNUM(f_dat)				((int8_t) (f_dat < 0) ? (-1) : \
										((f_dat > 0) ? (1) : (0)))


float util_angle_map_180(float f_input_angle_deg_f);


#endif /* INC_OSZKAR_UTILS_H_ */
