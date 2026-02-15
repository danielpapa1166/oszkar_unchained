/*
 * oszkar_gyroscope.h
 *
 *  Created on: Mar 20, 2024
 *      Author: papad
 */

#ifndef INC_OSZKAR_GYROSCOPE_H_
#define INC_OSZKAR_GYROSCOPE_H_

#include "main.h"
#include <stdint.h>

typedef struct gyro_data {
	float accel_X_f;
	float accel_Y_f;
	float accel_Z_f;
	float rot_X_f;
	float rot_Y_f;
	float rot_Z_f;
	float temperature;
}gyro_data_st;


void gyro_init(const I2C_HandleTypeDef * const f_i2c_sp);
void gyro_start_measurement(void);

#endif /* INC_OSZKAR_GYROSCOPE_H_ */
