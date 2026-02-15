/*
 * oszkar_odometry.h
 *
 *  Created on: Mar 6, 2024
 *      Author: papad
 */

#ifndef INC_OSZKAR_ODOMETRY_H_
#define INC_OSZKAR_ODOMETRY_H_


typedef enum motor_direction {
	motor_forward,
	motor_backward
} motor_direction_en;


void odo_set_motor_A_direction(motor_direction_en f_new_dir_en);
void odo_set_motor_B_direction(motor_direction_en f_new_dir_en);

// getter functions
void odo_get_encoder_data(int64_t * const f_encoder_A_data_i64, int64_t * const f_encoder_B_data_i64);
void odo_get_oszkar_position_orientation(float * const f_x_pos_f, float * const f_y_pos_f, float * const f_ori_f);
void odo_get_elapsed_time_ms(float * const f_elapsed_time_ms);
void odo_get_oszkar_velocity(float * const f_velocity);
void odo_get_oszkar_angular_velocities(float * const f_ang_vel_A, float * const f_ang_vel_B);
void odo_get_oszkar_filtered_angular_velocities(float * const f_ang_vel_A, float * const f_ang_vel_B);

// interrupt handler functions
void odo_update_position(void) ;
void odo_encoder_intr_A(void);
void odo_encoder_intr_B(void);



#endif /* INC_OSZKAR_ODOMETRY_H_ */
