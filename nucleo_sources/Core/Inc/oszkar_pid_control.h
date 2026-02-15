/*
 * oszkar_pid_control.h
 *
 *  Created on: Mar 8, 2024
 *      Author: papad
 */

#ifndef INC_OSZKAR_PID_CONTROL_H_
#define INC_OSZKAR_PID_CONTROL_H_

typedef struct pid_controller {
	float P; 				// proportional constant
	float I; 				// integral constant
	float D; 				// derivative  constant
	float dt; 				// delta time
	float setpoint; 		// desired output of the controller
	float measured_value;	// actual output of the controlled system
	float actual_error;		// setpoint_value - actual_value
	float error_lump_sum;	// commulative sum of error
	float previous_error; 	// error of the previous control cycle
	float control_value; 	// output of the controller, control value to be applied
}pid_controller_st;

void PID_control_init(pid_controller_st * const f_pid_controller_sp, float P, float I, float D);

void PID_control_update(
		pid_controller_st * const f_pid_controller_sp,
		float f_new_measurement_data,
		float f_elapsed_time_f,
		float f_actual_setpoint_f);


#endif /* INC_OSZKAR_PID_CONTROL_H_ */
