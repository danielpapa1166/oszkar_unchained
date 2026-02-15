/*
 * oszkar_motor_control.h
 *
 *  Created on: Mar 4, 2024
 *      Author: papad
 */

#ifndef INC_OSZKAR_MOTOR_CONTROL_H_
#define INC_OSZKAR_MOTOR_CONTROL_H_

#include "main.h"

void mot_ctrl_init(TIM_HandleTypeDef * f_motor_control_timer_sp);
void mot_ctrl_SetDuty_A(float f_duty_perc_f);
void mot_ctrl_SetDuty_B(float f_duty_perc_f);
void mot_ctrl_get_motor_duties(float * const f_duty_A, float * const f_duty_B);
void mot_ctrl_get_motor_setpoints(float * const f_setpoint_A_fp, float * const f_setpoint_B_fp);
void mot_ctrl_timer_elapsed_intr_handler(void);
void mot_ctrl_raise_timer_intr_flag(void);
#endif /* INC_OSZKAR_MOTOR_CONTROL_H_ */
