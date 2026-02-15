/*
 * oszkar_motion_control.c
 *
 *  Created on: Mar 8, 2024
 *      Author: papad
 */


// higher level module to control Oszkar's motion: translation and rotation
// motion can be controller
// 		- via bluetooth
// 		- point-to-point
// the purpose of this module is to provide motor angular velocity setpoint to the motor controller

#include "main.h"
#include <math.h>
#include <stdint.h>
#include "oszkar_motion_control.h"
#include "oszkar_odometry.h"
#include "oszkar_pid_control.h"
#include "oszkar_calc_time.h"
#include "oszkar_utils.h"


#define MOT_CTRL_MAX_ANGULAR_VELOCITY						((float) 800.0f) 	// maximum tick/sec to be requested
#define MOT_BLUETOOTH_VALIDITY_MAX_COUNT					((uint8_t)20) 		// after x motor control cycles the received data will be invalid

#define MOTION_VALIDATE_JOYSTICK_VALUE(val_f)				((uint8_t)((val_f <= 1) && (val_f >= -1)))

#define MOT_CTRL_SINGULARITY_REGION_DEG						((float) 45.0f)		// region of checking singularitiy: (180-x) & (-180+x)
#define MOT_CTRL_SINGULARITY_REGION_UP						((float) (180.0f - MOT_CTRL_SINGULARITY_REGION_DEG))
#define MOT_CTRL_SINGULARITY_REGION_LOW						((float) (- 180.0f + MOT_CTRL_SINGULARITY_REGION_DEG))

#define MOTION_CTRL_SUPERPOS_CTRL_ANGLE_LIM					((float) 15.0f) 	// limit of the change between position and full orientation control

#define MOTION_CONTROL_ORI_CONTROL_P_GAIN					((float) 20.00f)
#define MOTION_CONTROL_ORI_CONTROL_I_GAIN 					((float) 0.0f)
#define MOTION_CONTROL_ORI_CONTROL_D_GAIN 					((float) 0.00f)

#define MOTION_CONTROL_POS_CONTROL_P_GAIN					((float) 2500.0f) // apply the max velocity at 20cm error
#define MOTION_CONTROL_POS_CONTROL_I_GAIN 					((float) 0.0f)
#define MOTION_CONTROL_POS_CONTROL_D_GAIN 					((float) 0.00f)

// method of the motion control,
static motion_control_method_en m_motion_control_method_en = none;
static uint8_t m_motion_control_interrupt_flag_u8 = 0;

static uint32_t m_last_proc_tick_u32 = 0;

// data validity counter:
static uint8_t m_bluetooth_data_valitidty_counter_u8 = 0;

// --- motor control setpoints ---
static float m_motor_A_angular_velocity_setpoint = 0.0f;
static float m_motor_B_angular_velocity_setpoint = 0.0f;

// --- motion control setpoints ---
static uint8_t m_start_motion_flag_u8 = 0;
static uint8_t m_target_point_counter_u8 = 0;
static const float m_target_positions_fp[4][2] = {
		{1.0f, 0.0f},
		{1.0f, 1.0f},
		{0.0f, 1.0f},
		{0.0f, 0.0f}
};
static float m_motion_control_orientation_setpoint_f = 0.0f; 				// degrees
static float m_motion_control_2D_position_setpoint_fp[2] = { 0.0f, 0.0f }; 	// meters

// this buffer is to save the last position before switching from p2p to joystick control:
static float m_motion_control_last_point_to_point_pos[2] = { 0.0f, 0.0f };

// --- motion control structures ---
static pid_controller_st m_orientation_control_s = { 0 };
static pid_controller_st m_position_control_s = { 0 };


// ***********************
// *** local functions ***
// ***********************


static void motion_control_calculate_setpoint_from_joystick(
		float f_joystick_in_X, float f_joystick_in_Y,
		float * const f_motor_setpoint_A, float * const f_motor_setpoint_B) {


	// check input validity:
	if((!MOTION_VALIDATE_JOYSTICK_VALUE(f_joystick_in_X))
			|| (!MOTION_VALIDATE_JOYSTICK_VALUE(f_joystick_in_Y))) {

		// return with zeros:
		* f_motor_setpoint_A = 0.0f;
		* f_motor_setpoint_B = 0.0f;
		return;
	}


	// calculate gain:
	float l_joystick_gain_f = MOT_CTRL_MAX_ANGULAR_VELOCITY * sqrtf(
			f_joystick_in_X * f_joystick_in_X
			+ f_joystick_in_Y * f_joystick_in_Y);

	// to be reviewed...
	if((- f_joystick_in_Y) > 0 ) { // going forward (Y-coordinate flipped due to android canvas coordinate system definition
		* f_motor_setpoint_A = ((- f_joystick_in_Y) + (f_joystick_in_X)) * l_joystick_gain_f;
		* f_motor_setpoint_B = ((- f_joystick_in_Y) + (- f_joystick_in_X)) * l_joystick_gain_f;
	}
	else {
		* f_motor_setpoint_A = ((- f_joystick_in_Y) + (- f_joystick_in_X)) * l_joystick_gain_f;
		* f_motor_setpoint_B = ((- f_joystick_in_Y) + (f_joystick_in_X)) * l_joystick_gain_f;
	}

	return;
}


static void motion_control_calculate_test_setpoints(
		float f_joystick_in_X, float f_joystick_in_Y,
		float * const f_motor_setpoint_A, float * const f_motor_setpoint_B) {

	// calculate gain:
	float l_joystick_gain_f = MOT_CTRL_MAX_ANGULAR_VELOCITY * sqrtf(
			f_joystick_in_X * f_joystick_in_X
			+ f_joystick_in_Y * f_joystick_in_Y);


	if((l_joystick_gain_f / MOT_CTRL_MAX_ANGULAR_VELOCITY) < 0.5f) {
		// too low gain, dont do anything:
		*f_motor_setpoint_A = 0.0f;
		*f_motor_setpoint_B = 0.0f;
		return;
	}


	if((- f_joystick_in_Y) > 0 ) { // going forward (Y-coordinate flipped due to android canvas coordinate system definition
		*f_motor_setpoint_A = MOT_CTRL_MAX_ANGULAR_VELOCITY;
		*f_motor_setpoint_B = MOT_CTRL_MAX_ANGULAR_VELOCITY;
	}
	else {
		*f_motor_setpoint_A = - MOT_CTRL_MAX_ANGULAR_VELOCITY;
		*f_motor_setpoint_B = - MOT_CTRL_MAX_ANGULAR_VELOCITY;
	}

}


// this function calculates the orientation error, handling the angle cyclicity, and singularity
static float motion_control_calculate_orientation_error(float f_act_ori_f, float f_act_setpoint_f) {
	static float l_prev_ori_error_f = 0.0f;

	// map the angles to the +/-180 range:
	float l_act_ori_180 = util_angle_map_180(f_act_ori_f);
	float l_act_setpoint_180 = util_angle_map_180(f_act_setpoint_f);

	// calculate the error in the +/-180 range:
	float l_ori_error_180_f = util_angle_map_180(l_act_setpoint_180 - l_act_ori_180);

	// if no possible singularity:
	if(((l_ori_error_180_f < MOT_CTRL_SINGULARITY_REGION_UP)
			&& (l_ori_error_180_f > MOT_CTRL_SINGULARITY_REGION_LOW))
		|| ((l_prev_ori_error_f < MOT_CTRL_SINGULARITY_REGION_UP)
				&& (l_prev_ori_error_f > MOT_CTRL_SINGULARITY_REGION_LOW))) {
		// the previous or the actual is out of the warning range:


		// update prev error:
		l_prev_ori_error_f = l_ori_error_180_f;
		// return the calculated error:
		return l_ori_error_180_f;
	}

	// note: both the previous and actual error must be in the warning range,
	// to avoid errors during setpoint change

	// if in the warning range, but no sign swtich:
	if(UTIL_SIGNUM(l_prev_ori_error_f) == UTIL_SIGNUM(l_ori_error_180_f)) {
		// note: l_ori_error_180_f cannot be zero

		// update prev error:
		l_prev_ori_error_f = l_ori_error_180_f;
		// return the calculated error:
		return l_ori_error_180_f;
	}

	// in the warning range and sign switched: singularity happened
	// error jumped over the +/-180 deg line
	// convert back to the same signum with +/-360
	if(UTIL_SIGNUM(l_ori_error_180_f) == -1) {
		// jumped to the minus range
		l_ori_error_180_f += 360.0f;
	}
	else if (UTIL_SIGNUM(l_ori_error_180_f) == 1) {
		// jumped to the plus range:
		l_ori_error_180_f -= 360.0f;
	}
	else {
		_BREAKPOINT;
		// should not get here
	}


	// update prev error:
	l_prev_ori_error_f = l_ori_error_180_f;
	// return the calculated error:
	return l_ori_error_180_f;
}


// ************************
// *** global functions ***
// ************************

void motion_control_init(void) {
	PID_control_init(
			&m_orientation_control_s,
			MOTION_CONTROL_ORI_CONTROL_P_GAIN,
			MOTION_CONTROL_ORI_CONTROL_I_GAIN,
			MOTION_CONTROL_ORI_CONTROL_D_GAIN);

	PID_control_init(
			&m_position_control_s,
			MOTION_CONTROL_POS_CONTROL_P_GAIN,
			MOTION_CONTROL_POS_CONTROL_I_GAIN,
			MOTION_CONTROL_POS_CONTROL_D_GAIN);

	m_last_proc_tick_u32 = calc_time_get_current_tick();
}


// --- motion control method related getter and setter funtions:
// getter:
motion_control_method_en motion_get_motion_control_method(void) {
	return m_motion_control_method_en;
}

// setter:
void motion_set_motion_control_method(uint8_t f_bt_motion_ctrl_cfg_u8) {
	motion_control_method_en l_new_control_method_en = none;

	// received 2 bits of config data:
	if(f_bt_motion_ctrl_cfg_u8 == 0x00) {
		l_new_control_method_en = bluetooth_joystick_controlled;
	}
	else if(f_bt_motion_ctrl_cfg_u8 == 0x01) {
		l_new_control_method_en = point_to_point_control;
	}
	else if(f_bt_motion_ctrl_cfg_u8 == 0x02) {
		l_new_control_method_en = none; // this could be go-home mode...

	}
	else if(f_bt_motion_ctrl_cfg_u8 == 0x03) {
		l_new_control_method_en = none; // tbd...
	}
	else {
		// --- invalid config, should not get here ---
		l_new_control_method_en = none;
	}


	// if in the same mode: do nothing:
	if(m_motion_control_method_en == l_new_control_method_en) {
		return;
	}


	// --- transaction to a new mode ---
	m_motion_control_method_en = l_new_control_method_en;

	if(m_motion_control_method_en == bluetooth_joystick_controlled) {
		// init joystick contol mode:

		// save last postion:
		float l_temp_ori_f = 0;
		odo_get_oszkar_position_orientation(
				&m_motion_control_last_point_to_point_pos[0],
				&m_motion_control_last_point_to_point_pos[1],
				&l_temp_ori_f);
	}
	else if (m_motion_control_method_en == point_to_point_control) {
		// init point-to-point control mode:

		// recall last postion and set as new setpoint
		m_motion_control_2D_position_setpoint_fp[0] = m_motion_control_last_point_to_point_pos[0];
		m_motion_control_2D_position_setpoint_fp[1] = m_motion_control_last_point_to_point_pos[1];
	}

}


// this function calutes the motor setpoint if it is not joystick-controlled
void motion_control_exec_function(void) {
	// check for interrupt flag:
	if(m_motion_control_interrupt_flag_u8 == 0) {
		return; // no interrupt
	}

	// clear interrupt flag:
	m_motion_control_interrupt_flag_u8 = 0;

	// calculate elapsed time:
	float l_elapsed_time = calc_time_GetTimeMS(
			m_last_proc_tick_u32,
			calc_time_get_current_tick()) / 1000;

	m_last_proc_tick_u32 = calc_time_get_current_tick();

	if(m_motion_control_method_en == none) {
		// --- no valid motion control method selected:

		// set the motor setpoints to zero:
		m_motor_A_angular_velocity_setpoint = 0.0f;
		m_motor_B_angular_velocity_setpoint = 0.0f;
	}
	// --- joystick control ---
	else if(m_motion_control_method_en == bluetooth_joystick_controlled) {
		return; // Oszkar is controlled via joystick
	}
	// --- orientation control ---
	else if(m_motion_control_method_en == orientation_control) {
		// get actual orientation:
		float l_act_ori_f = 0, x = 0, y = 0;
		odo_get_oszkar_position_orientation(&x, &y, &l_act_ori_f);

		if(m_motion_control_orientation_setpoint_f > 45) {
			_BREAKPOINT;
		}

		// calculate the orientation error:
		float l_ori_error_f = - motion_control_calculate_orientation_error(
				l_act_ori_f, m_motion_control_orientation_setpoint_f);

		PID_control_update(
				&m_orientation_control_s,
				l_ori_error_f, 	// feed in the error
				l_elapsed_time,
				0.0f); 			// control setpoint is 0 (zero error)


		// limit the control setpoint:
		// UPPER limit of the motor control setpoint
		m_orientation_control_s.control_value =
				(MOT_CTRL_MAX_ANGULAR_VELOCITY > m_orientation_control_s.control_value)
				? (m_orientation_control_s.control_value)
				: (MOT_CTRL_MAX_ANGULAR_VELOCITY);

		// LOWER limit of the motor control setpoint
		m_orientation_control_s.control_value =
				(- MOT_CTRL_MAX_ANGULAR_VELOCITY < m_orientation_control_s.control_value)
				? (m_orientation_control_s.control_value)
				: (- MOT_CTRL_MAX_ANGULAR_VELOCITY);

		// set the desired setpoints
		m_motor_B_angular_velocity_setpoint = m_orientation_control_s.control_value;
		m_motor_A_angular_velocity_setpoint = - m_orientation_control_s.control_value;


	}
	// --- point-to-point control ---
	else if(m_motion_control_method_en == point_to_point_control) {

		// 1) get actual position and orientation:
		float l_act_ori_f = 0, l_act_x_pos_f = 0, l_act_y_pos_f = 0;
		odo_get_oszkar_position_orientation(&l_act_x_pos_f, &l_act_y_pos_f, &l_act_ori_f);

		// 2) calculate the position error:
		float l_act_2D_pos_error_fp[] = {
			m_motion_control_2D_position_setpoint_fp[0] - l_act_x_pos_f,
			m_motion_control_2D_position_setpoint_fp[1] - l_act_y_pos_f
		};

		// 3) calculate the desired orientation:
		float l_act_ori_setpoint_f_deg = atan2f(
				l_act_2D_pos_error_fp[1],
				l_act_2D_pos_error_fp[0]
				) * 180.0f / M_PI;

		// 4) get the motor setpoints for the given orientation setpoint:
		// calculate the orientation error:
		float l_ori_error_f = - motion_control_calculate_orientation_error(
				l_act_ori_f, l_act_ori_setpoint_f_deg);

		PID_control_update(
				&m_orientation_control_s,
				l_ori_error_f, 	// feed in the error
				l_elapsed_time,
				0.0f); 			// control setpoint is 0 (zero error)


		// limit the control setpoint:
		// UPPER limit of the motor control setpoint
		m_orientation_control_s.control_value =
				(MOT_CTRL_MAX_ANGULAR_VELOCITY > m_orientation_control_s.control_value)
				? (m_orientation_control_s.control_value)
				: (MOT_CTRL_MAX_ANGULAR_VELOCITY);

		// LOWER limit of the motor control setpoint
		m_orientation_control_s.control_value =
				(- MOT_CTRL_MAX_ANGULAR_VELOCITY < m_orientation_control_s.control_value)
				? (m_orientation_control_s.control_value)
				: (- MOT_CTRL_MAX_ANGULAR_VELOCITY);


		// 5) get the motor setpoints from the position error:
		float l_distance_error_f = sqrtf(
				l_act_2D_pos_error_fp[0] * l_act_2D_pos_error_fp[0]
				+ l_act_2D_pos_error_fp[1] * l_act_2D_pos_error_fp[1]);

		if(fabs(l_distance_error_f) < 0.05) {
			// target found, do not request any motor velocity
			m_motor_A_angular_velocity_setpoint = 0.0f;
			m_motor_B_angular_velocity_setpoint = 0.0f;


			// fetch the new target position:
			m_target_point_counter_u8++;
			if(m_target_point_counter_u8 >= 4) {
				m_target_point_counter_u8 = 0;
			}
			m_motion_control_2D_position_setpoint_fp[0] = m_target_positions_fp[m_target_point_counter_u8][0];
			m_motion_control_2D_position_setpoint_fp[1] = m_target_positions_fp[m_target_point_counter_u8][1];

			return;
		}

		PID_control_update(
				&m_position_control_s,
				-l_distance_error_f,
				l_elapsed_time,
				0.0f); // actual setpoint is always zero


		// 6) superposition of the two control loop gives the actual motor control setpoints:
		if((l_ori_error_f > MOTION_CTRL_SUPERPOS_CTRL_ANGLE_LIM) || (l_ori_error_f < -MOTION_CTRL_SUPERPOS_CTRL_ANGLE_LIM)) {
			// if the target is out of the view of +/-45 degrees

			// use only the orientation control result:
			m_motor_B_angular_velocity_setpoint = m_orientation_control_s.control_value;
			m_motor_A_angular_velocity_setpoint = - m_orientation_control_s.control_value;

			// ignore the position control, keep the lump sum zero:
			m_position_control_s.error_lump_sum = 0.0f;
		}
		else {
			float l_control_superpos_ratio_f = (fabs(l_ori_error_f) / MOTION_CTRL_SUPERPOS_CTRL_ANGLE_LIM); // how bad is the actual orientation

			// limit the position control control value:
			m_position_control_s.control_value =
					(MOT_CTRL_MAX_ANGULAR_VELOCITY < m_position_control_s.control_value) ?
							MOT_CTRL_MAX_ANGULAR_VELOCITY :
							m_position_control_s.control_value;

			m_motor_B_angular_velocity_setpoint =
					(m_orientation_control_s.control_value * l_control_superpos_ratio_f) 		// ori * perc
					+ (m_position_control_s.control_value * (1 - l_control_superpos_ratio_f));	// pos * (1 - perc)


			m_motor_A_angular_velocity_setpoint =
					( - m_orientation_control_s.control_value * l_control_superpos_ratio_f) // minus sign!
					+ (m_position_control_s.control_value * (1 - l_control_superpos_ratio_f));
		}


	}

}


uint8_t motion_get_bluetooth_data_validity_counter(void) {
	return m_bluetooth_data_valitidty_counter_u8;
}


// getter function to access the motor control setpoints
// dead man switch is raise to trigger immediate stop (zero duties on the motors)
uint8_t motion_get_motor_setpoints(float * const f_setpoint_A_f, float * const f_setpoint_B_f) {
	if(m_bluetooth_data_valitidty_counter_u8 == 0) {
		// data validity check
		* f_setpoint_A_f = 0.0f;
		* f_setpoint_B_f = 0.0f;
		return 1;
	}
	m_bluetooth_data_valitidty_counter_u8--; // decrease validity counter every getter call

	* f_setpoint_A_f = m_motor_A_angular_velocity_setpoint;
	* f_setpoint_B_f = m_motor_B_angular_velocity_setpoint;
	return 0;
}



// this function rceives the x-y position and calculates the motor setpoints
// on new bluetooth joystick data if Oszkar is joystick controlled:
void motion_set_new_joystick_data(float f_joystick_in_X, float f_joystick_in_Y) {
	// still reset the validity counter: dead man switch will be based on this
	m_bluetooth_data_valitidty_counter_u8 = MOT_BLUETOOTH_VALIDITY_MAX_COUNT;

	// --- decide between control methods ---
	if(m_motion_control_method_en == bluetooth_joystick_controlled) {
		// Oszkar bluetooth joystick controlled: calculate motor setpoints from the joystick postion:
		motion_control_calculate_setpoint_from_joystick(f_joystick_in_X, f_joystick_in_Y,
				&m_motor_A_angular_velocity_setpoint, &m_motor_B_angular_velocity_setpoint);
		return;
	}
	else if (m_motion_control_method_en == orientation_control) {
		// orientation control:

		// calculate desired orientation form the joystick position:
		//m_motion_control_orientation_setpoint_f = atan2f(f_joystick_in_Y, f_joystick_in_X) * 180.0 / M_PI;
		m_motion_control_orientation_setpoint_f = 180.0f; // todo: review this...
		return;
	}
	else if(m_motion_control_method_en == point_to_point_control) {
		// set the actual 2D setpoint:
		/*m_motion_control_2D_position_setpoint_fp[0] = -1.0f; // [m]
		m_motion_control_2D_position_setpoint_fp[1] = 0.0f; // [m]*/




	}
	else if (m_motion_control_method_en == test_mode_1) {
		// for testing:
		motion_control_calculate_test_setpoints(f_joystick_in_X, f_joystick_in_Y,
				&m_motor_A_angular_velocity_setpoint, &m_motor_B_angular_velocity_setpoint);

		return;

	}
}


void motion_control_raise_intr_flag(void) {
	m_motion_control_interrupt_flag_u8 = 1;
}


