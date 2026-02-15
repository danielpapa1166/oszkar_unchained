/*
 * oszkar_odometry.c
 *
 *  Created on: Mar 6, 2024
 *      Author: papad
 */


#include <stdint.h>
#include "oszkar_odometry.h"
#include "oszkar_calc_time.h"
#include <math.h>
#include "main.h"
#include "oszkar_movmean_filter.h"
#include "oszkar_utils.h"


#define ODO_CONV_ENCODER_TICK_TO_METERS(enc_val_si64) 		(((float) 0.00025f) * (float)enc_val_si64) // meters per tick: 1/4000
#define ODO_OSZKAR_WHEEL_GAUGE								((float)0.215) // 21.5 cm
#define ODO_OSZKAR_ORI_CALIB_VAL							((float)0.9570f)
//#define ODO_CONV_RADIAN_TO_DEGREES(rad_val_f)				((float)((float)rad_val_f * m_rad_to_deg_conv_f ))

// **************************
// *** internal variables ***
// **************************


//static const float m_rad_to_deg_conv_f = (180.0f / (float)M_PI);



static int64_t m_motor_A_encoder_cnt_si64 = 0;
static int64_t m_motor_B_encoder_cnt_si64 = 0;

static motor_direction_en m_motor_A_direction_en = motor_forward;
static motor_direction_en m_motor_B_direction_en = motor_forward;

// ---------------------------------------------
// --- position calculation global variables ---
// ---------------------------------------------

static float m_oszkar_x_global_position_f = 0; 	// meters
static float m_oszkar_y_global_position_f = 0; 	// meters
static float m_oszkar_orientation_f = 0; 		// radian
static float m_oszkar_orientation_degrees_f = 0; // degrees
static float m_elapsedMS_f; 					// elapsed time in milliseconds
static float m_oszkar_velocity_mps = 0;			// meters per seconds

static int64_t m_motor_A_encoder_previous_cnt_si64 = 0;
static int64_t m_motor_B_encoder_previous_cnt_si64 = 0;
static uint32_t m_oszkar_prev_timer_intr_cnt_u32 = 0;



typedef struct angular_velocity {
	uint32_t encoder_measurement_start_proc_tick;
	uint32_t encoder_measurement_end_proc_tick;
	int64_t elapsed_encoder_tick;
	float act_angular_velocity_f;
	move_average_filter_st filter_st;
}angular_velocity_st;



static angular_velocity_st m_motor_A_angular_velocity_st = {0};
static angular_velocity_st m_motor_B_angular_velocity_st = {0};


static float m_motor_A_angular_velocity_f = 0; 				// angular velocity = 1 / enc_intr_elapsed_time (signed!)
static float m_motor_B_angular_velocity_f = 0; 				// angular velocity = 1 / enc_intr_elapsed_time (signed!)

static uint32_t m_motor_A_enc_meas_window_start_proc_tick = 0;
static uint32_t m_motor_A_enc_meas_window_act_proc_tick = 0;
static uint32_t m_motor_B_enc_meas_window_start_proc_tick = 0;
static uint32_t m_motor_B_enc_meas_window_act_proc_tick = 0;



static void odo_calc_angular_velocity_st(angular_velocity_st * const f_ang_vel_st, float f_timer_elapsed_time_f) {

	float l_angular_velocity_f = 0;
	float l_encoder_elaped_time_f = 0;

	f_ang_vel_st->act_angular_velocity_f = 0;


	if( (f_ang_vel_st->encoder_measurement_end_proc_tick) != 0
			&& (f_ang_vel_st->encoder_measurement_start_proc_tick) != 0) {

		l_encoder_elaped_time_f = calc_time_GetTimeMS(
				(f_ang_vel_st->encoder_measurement_start_proc_tick),
				(f_ang_vel_st->encoder_measurement_end_proc_tick));

		// calculate the valid number of encoder ticks:
		// the first tick is ignored in the measurement window -> elapsed time calculated
		int64_t l_act_diff_si64
			= (f_ang_vel_st->elapsed_encoder_tick > 0)
			? (f_ang_vel_st->elapsed_encoder_tick - 1)
			: (f_ang_vel_st->elapsed_encoder_tick + 1);

		f_ang_vel_st->act_angular_velocity_f = ((float)(l_act_diff_si64)) / l_encoder_elaped_time_f * 1000;

	}
	else {
		if(f_ang_vel_st->elapsed_encoder_tick >= 1 || f_ang_vel_st->elapsed_encoder_tick <= -1) {
			// in this case f_elapsed_ticks_s64 must be +/-1

			// use the "old" method:
			f_ang_vel_st->act_angular_velocity_f = ((float)(f_ang_vel_st->elapsed_encoder_tick)) / f_timer_elapsed_time_f * 1000;

			// not that precise since the total elapsed time between the timer interrupts is taken into the calculation
		}
	}

	// if no interrupt occured, the whole if-else block is skipped, and the velocity remains 0


	// clear both buffers:
	f_ang_vel_st->encoder_measurement_end_proc_tick = 0;
	f_ang_vel_st->encoder_measurement_start_proc_tick = 0;
}


// setter
void odo_set_motor_A_direction(motor_direction_en f_new_dir_en) {
	m_motor_A_direction_en = f_new_dir_en;
}

// setter
void odo_set_motor_B_direction(motor_direction_en f_new_dir_en) {
	m_motor_B_direction_en = f_new_dir_en;
}


// data getter function:
void odo_get_encoder_data(int64_t * const f_encoder_A_data_s64, int64_t * const f_encoder_B_data_s64) {
	* f_encoder_A_data_s64 = m_motor_A_encoder_cnt_si64;
	* f_encoder_B_data_s64 = m_motor_B_encoder_cnt_si64;
}

void odo_get_oszkar_position_orientation(
		float * const f_x_pos_f,
		float * const f_y_pos_f,
		float * const f_ori_f) {

	* f_x_pos_f = m_oszkar_x_global_position_f;
	* f_y_pos_f = m_oszkar_y_global_position_f;
	* f_ori_f = m_oszkar_orientation_degrees_f;

}

void odo_get_elapsed_time_ms(float * const f_elapsed_time_ms) {
	* f_elapsed_time_ms = m_elapsedMS_f;
}

void odo_get_oszkar_velocity(float * const f_velocity) {
	* f_velocity = m_oszkar_velocity_mps;
}


void odo_get_oszkar_angular_velocities(float * const f_ang_vel_A, float * const f_ang_vel_B) {
	* f_ang_vel_A = m_motor_A_angular_velocity_st.act_angular_velocity_f;
	* f_ang_vel_B = m_motor_B_angular_velocity_st.act_angular_velocity_f;
}

void odo_get_oszkar_filtered_angular_velocities(float * const f_ang_vel_A, float * const f_ang_vel_B) {
	* f_ang_vel_A = m_motor_A_angular_velocity_st.filter_st.data_f;
	* f_ang_vel_B = m_motor_B_angular_velocity_st.filter_st.data_f;
}



// this function only called from the motor control timer intrerrupt handler
void odo_update_position(void) {

	//HAL_GPIO_TogglePin(TEST_PIN_GPIO_Port, TEST_PIN_Pin);

	// get actual processor count:
	uint32_t l_act_proc_cnt_u32 = calc_time_get_current_tick();



	// calculate elapsed time:
	m_elapsedMS_f = calc_time_GetTimeMS(
			m_oszkar_prev_timer_intr_cnt_u32, 		// start time
			l_act_proc_cnt_u32); 					// end time

	// update previous time tick:
	m_oszkar_prev_timer_intr_cnt_u32 = l_act_proc_cnt_u32;

	// change in encoder tick since the last update:
	int64_t l_encoder_A_diff_si64 = m_motor_A_encoder_cnt_si64 - m_motor_A_encoder_previous_cnt_si64;
	int64_t l_encoder_B_diff_si64 = m_motor_B_encoder_cnt_si64 - m_motor_B_encoder_previous_cnt_si64;

	// --- calculate angular velocity ---

	// elapsed time between the encoder ticks (not equal to the elapsed time between timer interrupts!):
	m_motor_A_angular_velocity_st.elapsed_encoder_tick = l_encoder_A_diff_si64;
	odo_calc_angular_velocity_st(&m_motor_A_angular_velocity_st, m_elapsedMS_f);

	m_motor_B_angular_velocity_st.elapsed_encoder_tick = l_encoder_B_diff_si64;
	odo_calc_angular_velocity_st(&m_motor_B_angular_velocity_st, m_elapsedMS_f);


	// update angular velocity filter:
	// --- A ---
	movmean_filter_update(
		&m_motor_A_angular_velocity_st.filter_st, 				// filter structure
		m_motor_A_angular_velocity_st.act_angular_velocity_f	// new sample
	);

	// --- B ---
	movmean_filter_update(
		&m_motor_B_angular_velocity_st.filter_st, 				// filter structure
		m_motor_B_angular_velocity_st.act_angular_velocity_f	// new sample
	);


	// update the last encoder data:
	m_motor_A_encoder_previous_cnt_si64 = m_motor_A_encoder_cnt_si64;
	m_motor_B_encoder_previous_cnt_si64 = m_motor_B_encoder_cnt_si64;

	// calculate distance in meters:
	float l_A_wheel_diff = ODO_CONV_ENCODER_TICK_TO_METERS(l_encoder_A_diff_si64);
	float l_B_wheel_diff = ODO_CONV_ENCODER_TICK_TO_METERS(l_encoder_B_diff_si64);

	// covered distance
	float l_delta_distance_f = (l_A_wheel_diff + l_B_wheel_diff) / 2;

	uint32_t RUNTIME_MEAS_tick_2 = calc_time_get_current_tick();

	// change in X position:
	float l_delta_X = cosf(m_oszkar_orientation_f) * l_delta_distance_f;
	// chnage in Y position:
	float l_delta_Y = sinf(m_oszkar_orientation_f) * l_delta_distance_f;

	// calculate orientation change:
	float l_delta_phi_f = atan2f((l_B_wheel_diff - l_A_wheel_diff), ODO_OSZKAR_WHEEL_GAUGE) * ODO_OSZKAR_ORI_CALIB_VAL;





	// add the change to the global position:
	m_oszkar_x_global_position_f += l_delta_X;
	m_oszkar_y_global_position_f += l_delta_Y;
	// add the change to the global orientation:
	m_oszkar_orientation_f += l_delta_phi_f;

	// calculate the orientation in degrees:
	float l_delta_phi_rad_f = UTIL_RAD_TO_DEG_f(l_delta_phi_f);
	m_oszkar_orientation_degrees_f += l_delta_phi_rad_f;

	// map into the range of +/- 180 degrees:
	uint32_t RUNTIME_MEAS_tick_3 = calc_time_get_current_tick();

	m_oszkar_orientation_degrees_f = util_angle_map_180(m_oszkar_orientation_degrees_f);

	uint32_t RUNTIME_MEAS_tick_4 = calc_time_get_current_tick();

	// --- calculate velocity ---

	// v = s / t:
	m_oszkar_velocity_mps = l_delta_distance_f / m_elapsedMS_f * 1000.0f;

}




// this function is called upon the A encoder interrupt:
void odo_encoder_intr_A(void) {

	// check motor direction and increase or decrease counter accordingly:
	if(m_motor_A_direction_en == motor_forward) {
		m_motor_A_encoder_cnt_si64++;
	}
	else {
		m_motor_A_encoder_cnt_si64--;
		//m_motor_A_enc_tick_based_ang_vel *= (-1); // switch sign
	}

	// --- for angular velocity measurement ---
	if(m_motor_A_enc_meas_window_start_proc_tick == 0) {
		// first encoder tick between two timer interrupts
		m_motor_A_angular_velocity_st.encoder_measurement_start_proc_tick = calc_time_get_current_tick();
		// this variable is cleared in the timer interrupt
	}
	else {
		// in the following cycles in the measurement window, set the actual tick value
		m_motor_A_angular_velocity_st.encoder_measurement_end_proc_tick = calc_time_get_current_tick();
		// the difference will give the actual elapsed time for the angular velocity calculation
	}


}


// this function is called upon the B encoder interrupt:
void odo_encoder_intr_B(void) {
	// check motor direction and increase or decrease counter accordingly:
	if(m_motor_B_direction_en == motor_forward) {
		m_motor_B_encoder_cnt_si64++;
	}
	else {
		m_motor_B_encoder_cnt_si64--;
		//m_motor_B_enc_tick_based_ang_vel *= (-1); // switch sign
	}


	// --- for angular velocity measurement ---
	if(m_motor_B_enc_meas_window_start_proc_tick == 0) {
		// first encoder tick between two timer interrupts
		m_motor_B_angular_velocity_st.encoder_measurement_start_proc_tick = calc_time_get_current_tick();
		// this variable is cleared in the timer interrupt
	}
	else {
		// in the following cycles in the measurement window, set the actual tick value
		m_motor_B_angular_velocity_st.encoder_measurement_end_proc_tick = calc_time_get_current_tick();
		// the difference will give the actual elapsed time for the angular velocity calculation
	}

}
