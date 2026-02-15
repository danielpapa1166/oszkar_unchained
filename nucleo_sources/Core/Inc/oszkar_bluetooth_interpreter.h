/*
 * nucleo_watering_bluetooth_interpreter.h
 *
 *  Created on: Feb 1, 2024
 *      Author: papad
 */

#ifndef INC_NUCLEO_WATERING_BLUETOOTH_NUCLEO_WATERING_BLUETOOTH_INTERPRETER_H_
#define INC_NUCLEO_WATERING_BLUETOOTH_NUCLEO_WATERING_BLUETOOTH_INTERPRETER_H_

#include "oszkar_bluetooth_low_level.h"


void BT_intrprt_check_for_new_msg(void) ;

void BT_intrprt_get_last_joystick_values(float * const f_joystick_X_pos, float * const f_joystick_Y_pos) ;

#endif /* INC_NUCLEO_WATERING_BLUETOOTH_NUCLEO_WATERING_BLUETOOTH_INTERPRETER_H_ */
