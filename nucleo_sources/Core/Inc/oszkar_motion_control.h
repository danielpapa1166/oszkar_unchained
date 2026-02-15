/*
 * oszkar_motion_control.h
 *
 *  Created on: Mar 8, 2024
 *      Author: papad
 */

#ifndef INC_OSZKAR_MOTION_CONTROL_H_
#define INC_OSZKAR_MOTION_CONTROL_H_


typedef enum motion_control_method {
	bluetooth_joystick_controlled,
	translation_control,
	orientation_control,
	point_to_point_control,
	test_mode_1,
	none
}motion_control_method_en;

void motion_control_init(void);
motion_control_method_en motion_get_motion_control_method(void);
void motion_set_motion_control_method(uint8_t f_bt_motion_ctrl_cfg_u8);
void motion_set_new_joystick_data(float f_new_joystick_x_f, float f_new_joystick_y_f);
uint8_t motion_get_bluetooth_data_validity_counter(void);
uint8_t motion_get_motor_setpoints(float * const f_setpoint_A_f, float * const f_setpoint_B_f);
void motion_control_exec_function(void);
void motion_control_raise_intr_flag(void) ;
#endif /* INC_OSZKAR_MOTION_CONTROL_H_ */
