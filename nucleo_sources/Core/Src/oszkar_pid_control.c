/*
 * oszkar_pid_control.c
 *
 *  Created on: Mar 8, 2024
 *      Author: papad
 */

#include "oszkar_pid_control.h"

void PID_control_init(pid_controller_st * const f_pid_controller_sp,
		float P,
		float I,
		float D) {

	f_pid_controller_sp->P = P;
	f_pid_controller_sp->I = I;
	f_pid_controller_sp->D = D;

}



void PID_control_update(
		pid_controller_st * const f_pid_controller_sp,
		float f_new_measurement_data,
		float f_elapsed_time_f,
		float f_actual_setpoint_f) {

	// set actual setpoint:
	f_pid_controller_sp->setpoint = f_actual_setpoint_f;

	// set new sample:
	f_pid_controller_sp->measured_value = f_new_measurement_data;

	// set elapsed time:
	f_pid_controller_sp->dt = f_elapsed_time_f;

	// calculate error:
	f_pid_controller_sp->actual_error
		= f_pid_controller_sp->setpoint - f_pid_controller_sp->measured_value;

	// add to the lump sum:
	if(f_pid_controller_sp->I != 0.0f) {
		f_pid_controller_sp->error_lump_sum
			+= (f_pid_controller_sp->actual_error * f_pid_controller_sp->dt);
	}


	// calculate the control value:
	f_pid_controller_sp->control_value
		= f_pid_controller_sp->actual_error * f_pid_controller_sp->P 		// proportional gain
		+ f_pid_controller_sp->error_lump_sum * f_pid_controller_sp->I; 	// integral gain
		// no derivative gain yet...

	if(f_pid_controller_sp->D == 0.0f 				// no derivator
			|| f_pid_controller_sp->dt < 1e-3		// elapsed time is below 1ms
			) {
		// do not calculate with the D term
		return;

	}

	// calculate the derivtive error
	float l_error_diff_f = f_pid_controller_sp->actual_error - f_pid_controller_sp->previous_error;
	f_pid_controller_sp->previous_error = f_pid_controller_sp->actual_error;
	float l_derivative_term = f_pid_controller_sp->D * l_error_diff_f / f_pid_controller_sp->dt;

	// add the derivative term:
	f_pid_controller_sp->control_value += l_derivative_term;

}
