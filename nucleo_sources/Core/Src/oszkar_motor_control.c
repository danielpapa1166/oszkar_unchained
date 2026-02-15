/*
 * oszkar_motor_control.c
 *
 *  Created on: Mar 4, 2024
 *      Author: papad
 */

#include "oszkar_motor_control.h"
#include "oszkar_odometry.h"
#include "oszkar_bluetooth_interpreter.h"
#include "oszkar_calc_time.h"
#include "oszkar_motion_control.h"
#include "oszkar_pid_control.h"


#include "main.h"
#include <stdint.h>
#include <math.h>
#include <float.h>


// compiler flag to use fixed PWM duty FOR TESTING:
#define MOT_CTRL_FIX_DUTY_TEST_FLAG 		0


// motor A PWM setter:
#define MOT_CTRL_SET_MOTOR_A_CH1_PWM_LOAD(load_u32) 		( m_motor_control_pwm_timer_sp->Instance->CCR1 = ((uint32_t)load_u32) )
#define MOT_CTRL_SET_MOTOR_A_CH2_PWM_LOAD(load_u32) 		( m_motor_control_pwm_timer_sp->Instance->CCR2 = ((uint32_t)load_u32) )

// motor B PWM setter:
#define MOT_CTRL_SET_MOTOR_B_CH1_PWM_LOAD(load_u32) 		( m_motor_control_pwm_timer_sp->Instance->CCR3 = ((uint32_t)load_u32) )
#define MOT_CTRL_SET_MOTOR_B_CH2_PWM_LOAD(load_u32) 		( m_motor_control_pwm_timer_sp->Instance->CCR4 = ((uint32_t)load_u32) )


#define MOT_CTRL_MAX_DUTY_ABS_VAL							((float) 95.0f)

															// original:
#define MOT_CTRL_PID_P_GAIN		((float) 0.07f ) 			// ((float) 0.0025f )
#define MOT_CTRL_PID_I_GAIN		((float) 0.35f )			// ((float) 0.35f )
#define MOT_CTRL_PID_D_GAIN		((float) 0.001f )


// local variables:
static float m_motor_A_duty_val_f = 0.0f;
static float m_motor_B_duty_val_f = 0.0f;
static float m_new_duty_val_A = 0.0f;
static float m_new_duty_val_B = 0.0f;
static TIM_HandleTypeDef * m_motor_control_pwm_timer_sp = NULL ;
static uint8_t m_timer_interrupt_flag_u8 = 0;


/*typedef struct pid_controller {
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
}pid_controller_st;*/


static pid_controller_st m_motor_A_controller_s = {0};
static pid_controller_st m_motor_B_controller_s = {0};

static uint32_t m_previous_proc_tick_u32 = 0;
static float m_motor_A_setpoint_f = 0.0f;
static float m_motor_B_setpoint_f = 0.0f;


// this local function calculates the register load values
// for the two PWM channel from the given duty value in percentage
static void mot_ctrl_calc_reg_vals_from_duty(
		float * const f_in_duty_f,
		uint32_t * const f_ch1_duty_u32,
		uint32_t * const f_ch2_duty_u32) {



	// upper limit on duty
	if((* f_in_duty_f) > 95.0f) {
		(* f_in_duty_f) = 95.0f;
	}

	// lower limit on duty
	if((* f_in_duty_f) < - 95.0f /*0.0f*/) {
		(* f_in_duty_f) = - 95.0f /* 0.0f*/;
	}

	uint32_t l_duty_reg_load_u32;
	uint32_t l_pwm_register_max_load_value_u32 = m_motor_control_pwm_timer_sp->Instance->ARR;

	if((-5.0f < (* f_in_duty_f)) && ((* f_in_duty_f) < 5.0f)) {
		// if in range of -10 ... +10, do not apply any duty, zero out both channels:
		l_duty_reg_load_u32 = 0;

		// zeroing out means setting max timer load value
		// this will keep the PWM pin high
		* f_ch1_duty_u32 = l_pwm_register_max_load_value_u32;
		* f_ch2_duty_u32= l_pwm_register_max_load_value_u32;

		return ;
	}


	// if out of range of -10 ... +10: calculate the actual value:
	l_duty_reg_load_u32 = (uint32_t)((float)(m_motor_control_pwm_timer_sp->Instance->ARR) * ((* f_in_duty_f) + 100.0f) / 200.0f);

	// set on the buffer:
	* f_ch1_duty_u32 = l_duty_reg_load_u32;
	* f_ch2_duty_u32 = (m_motor_control_pwm_timer_sp->Instance->ARR) - l_duty_reg_load_u32;


}



void mot_ctrl_init(TIM_HandleTypeDef * f_motor_control_timer_sp) {

	// set PWM timer handler pointer:
	m_motor_control_pwm_timer_sp = f_motor_control_timer_sp;

	// set pwm timer parameters
	m_motor_control_pwm_timer_sp->Instance->CR1=0x0260;		// control register 1
	m_motor_control_pwm_timer_sp->Instance->CR2=0x0260; 	// control register 2
	m_motor_control_pwm_timer_sp->Instance->BDTR=0x8000;	// break and dead-time register
	m_motor_control_pwm_timer_sp->Instance->CCMR1=0x7070; 	// Capture Compare Mode Register
	m_motor_control_pwm_timer_sp->Instance->CR1 |= 0x0001;
	m_motor_control_pwm_timer_sp->Instance->CCMR2=0x7070; 	// Capture Compare Mode Register

	mot_ctrl_SetDuty_A(0.0f);
	mot_ctrl_SetDuty_B(0.0f);

	// initialize PID controllers:
	m_motor_A_controller_s.P = MOT_CTRL_PID_P_GAIN;
	m_motor_A_controller_s.I = MOT_CTRL_PID_I_GAIN;
	m_motor_A_controller_s.D = MOT_CTRL_PID_D_GAIN;

	m_motor_B_controller_s.P = MOT_CTRL_PID_P_GAIN;
	m_motor_B_controller_s.I = MOT_CTRL_PID_I_GAIN;
	m_motor_B_controller_s.D = MOT_CTRL_PID_D_GAIN;

	// init previous processor tick
	m_previous_proc_tick_u32 = calc_time_get_current_tick();

}



void mot_ctrl_SetDuty_A(float f_duty_perc_f) {
	if(m_motor_control_pwm_timer_sp == NULL) {
		return;
	}

	uint32_t l_ch1_duty_u32, l_ch2_duty_u32;

	// save the input:
	m_motor_A_duty_val_f = f_duty_perc_f;

	// calculate timer register load values:
	mot_ctrl_calc_reg_vals_from_duty(
			&m_motor_A_duty_val_f,
			&l_ch1_duty_u32,
			&l_ch2_duty_u32);


	// set the values:
	MOT_CTRL_SET_MOTOR_A_CH1_PWM_LOAD(l_ch1_duty_u32);
	MOT_CTRL_SET_MOTOR_A_CH2_PWM_LOAD(l_ch2_duty_u32);


	// set the motor direction:
	motor_direction_en l_motor_dir_en
		= (m_motor_A_duty_val_f > 0)
			? (motor_forward) : (motor_backward);

	odo_set_motor_A_direction(l_motor_dir_en);
}


void mot_ctrl_SetDuty_B(float f_duty_perc_f) {
	if(m_motor_control_pwm_timer_sp == NULL) {
		return;
	}
	uint32_t l_ch1_duty_u32, l_ch2_duty_u32;

	// save the input:
	m_motor_B_duty_val_f = f_duty_perc_f;

	// calculate timer register load values (this function also saturates the input duty value)
	mot_ctrl_calc_reg_vals_from_duty(
			&m_motor_B_duty_val_f,
			&l_ch1_duty_u32,
			&l_ch2_duty_u32);


	// set the values:
	MOT_CTRL_SET_MOTOR_B_CH1_PWM_LOAD(l_ch1_duty_u32);
	MOT_CTRL_SET_MOTOR_B_CH2_PWM_LOAD(l_ch2_duty_u32);

	// set the motor direction:
	motor_direction_en l_motor_dir_en
		= (m_motor_B_duty_val_f > 0)
			? (motor_forward) : (motor_backward);

	odo_set_motor_B_direction(l_motor_dir_en);

}


void mot_ctrl_get_motor_duties(float * const f_duty_A, float * const f_duty_B) {
	* f_duty_A = m_new_duty_val_A;
	* f_duty_B = m_new_duty_val_B;
}


void mot_ctrl_get_motor_setpoints(float * const f_setpoint_A_fp, float * const f_setpoint_B_fp) {
	* f_setpoint_A_fp = m_motor_A_setpoint_f;
	* f_setpoint_B_fp = m_motor_B_setpoint_f;
}



void mot_ctrl_timer_elapsed_intr_handler(void) {
	if(m_timer_interrupt_flag_u8 == 0) {
		return; // no interrupt occured
	}


	if(m_motor_control_pwm_timer_sp == NULL) {
		return; // timer not yet defined
	}


	// --- interrupt occured ---

	// clear flag:
	m_timer_interrupt_flag_u8 = 0;

	// evaluate encoder data
	odo_update_position();

	// calculate the new motor setpoints:
	uint8_t l_dead_man_switch_u8 = motion_get_motor_setpoints(&m_motor_A_setpoint_f, &m_motor_B_setpoint_f);


	// calculate elapsed time (BEFORE DAED MAN SWITCH!):
	uint32_t l_act_proc_tick_u32 = calc_time_get_current_tick();
	float l_elapsed_time_f = calc_time_GetTimeMS(m_previous_proc_tick_u32, l_act_proc_tick_u32) / 1000.0f;
	m_previous_proc_tick_u32 = l_act_proc_tick_u32;


	if(l_dead_man_switch_u8) {
		// set zeros:
		m_new_duty_val_A = 0.0f;
		m_new_duty_val_B = 0.0f;
		mot_ctrl_SetDuty_A(m_new_duty_val_A);
		mot_ctrl_SetDuty_B(m_new_duty_val_B);

		// clean out integrator buffer:
		m_motor_A_controller_s.error_lump_sum = 0.0f;
		m_motor_B_controller_s.error_lump_sum = 0.0f;
		return;
	}

	// get measured (and filtered) data:
	float l_new_angular_velocity_A = 0.0f, l_new_angular_velocity_B = 0.0f;
	odo_get_oszkar_filtered_angular_velocities(&l_new_angular_velocity_A, &l_new_angular_velocity_B);



	// apply the motor controllers:
	PID_control_update(
			&m_motor_A_controller_s,
			l_new_angular_velocity_A,
			l_elapsed_time_f,
			m_motor_A_setpoint_f
	);
	PID_control_update(
			&m_motor_B_controller_s,
			l_new_angular_velocity_B,
			l_elapsed_time_f,
			m_motor_B_setpoint_f
	);

#if MOT_CTRL_FIX_DUTY_TEST_FLAG
	// ****** onyl for testing ******
	if(m_motor_A_setpoint_f > 20) {
			// set the new duty value:
		m_new_duty_val_A = 50; // m_motor_A_controller_s.control_value;
		m_new_duty_val_B = 50; // m_motor_B_controller_s.control_value;
	}
	else {
		m_new_duty_val_A = 0; // m_motor_A_controller_s.control_value;
		m_new_duty_val_B = 0; // m_motor_B_controller_s.control_value;
	}
#else
	m_new_duty_val_A = m_motor_A_controller_s.control_value;
	m_new_duty_val_B = m_motor_B_controller_s.control_value;
#endif

	// set calculated duty values:
	mot_ctrl_SetDuty_A(m_new_duty_val_A);
	mot_ctrl_SetDuty_B(m_new_duty_val_B);



}


void mot_ctrl_raise_timer_intr_flag(void) {
	m_timer_interrupt_flag_u8 = 1;
}

