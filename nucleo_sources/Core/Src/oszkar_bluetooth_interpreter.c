/*
 * nucleo_watering_bluetooth_interpreter.c
 *
 *  Created on: Feb 1, 2024
 *      Author: papad
 */


#include <string.h>
#include "main.h"
#include <stdint.h>
#include "oszkar_bluetooth_interpreter.h"
#include "oszkar_motor_control.h"
#include "oszkar_odometry.h"
#include "oszkar_calc_time.h"
#include "oszkar_motion_control.h"


#define BT_INTRPRT_COMMAND_KEY_MOTOR_ALL_ON 	((uint8_t *) "M1")
#define BT_INTRPRT_COMMAND_KEY_MOTOR_ALL_OFF	((uint8_t *) "M0")
#define BT_INTRPRT_COMMAND_KEY_MOTOR_ALL_BACK	((uint8_t *) "MB")


#define BR_INTRPRT_COMMAND_UNKNOWN_CMD_RESPONSE	((uint8_t * )("serr\r\n"))
#define BR_INTRPRT_COMMAND_ACK_RESPONSE			((uint8_t * )("ack\r\n"))

#define BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE	((uint8_t) 10) // number of floating point numbers in a bluetooth status frame

static char m_new_msg_buff_cp[16] = {0};

static float m_last_joystick_position_X = 0;
static float m_last_joystick_position_Y = 0;

typedef struct config_data {
	uint8_t motion_control_method : 2;		// 0:1
	uint8_t vacuum_mode : 2;				// 2:3
	uint8_t unused : 4;						// 4:7
}config_data_st;

typedef union config_data_conv {
	uint8_t input_byte;
	config_data_st config_out;
}config_data_conv_un;


static float BT_intrprt_conv_byte_arr_to_float(const char * const f_input_4bytes_array) {
	// create conversion union:
	typedef union conv_byte_to_float {
		char bytes[4];
		float data_f;
	}conv_byte_to_float_un;
	conv_byte_to_float_un l_conv_un;

	// copy bytes into the conversion buffer:
	memcpy(&l_conv_un.bytes[0], f_input_4bytes_array, sizeof(char) * 4);

	// return converted float value:
	return l_conv_un.data_f;

}

static void BT_intrprt_conv_float_to_byte_arr(float f_float_input_data_f, uint8_t * const f_output_buf_pu8) {
	// create conversion union:
	typedef union conv_byte_to_float {
		char bytes[4];
		float data_f;
	}conv_byte_to_float_un;
	conv_byte_to_float_un l_conv_un;

	// set floating point data:
	l_conv_un.data_f = f_float_input_data_f;

	// copy byte array into the buffer:
	memcpy(f_output_buf_pu8, l_conv_un.bytes, sizeof(uint8_t) * 4);
	return;

}


static uint8_t BT_intrprt_check_joystick_data_header_footer(char * f_cmd_buff) {
	// header: 		"OJ"			bytes 0:1
	// payload: 	"xxxxyyyy"		bytes 2:9
	// payload: 	"b"				bytes 10
	// footer: 		"\r\n"			bytes 11:12 -> footer is not handler here

	if(f_cmd_buff[0] == 'O' && f_cmd_buff[1] == 'J') {
		// return true if header passes:
		return 1;
	}
	else {
		return 0;
	}

}

static void BT_intrprt_get_convert_joystick_position(
		const char * const f_cmd_buff,
		float * const f_joystick_X_pos_f,
		float * const f_joystick_Y_pos_f ) {


	* f_joystick_X_pos_f = BT_intrprt_conv_byte_arr_to_float(&f_cmd_buff[0]);
	* f_joystick_Y_pos_f = BT_intrprt_conv_byte_arr_to_float(&f_cmd_buff[4]);

}


static void BT_intrprt_set_encoder_response(int64_t f_enc_A, int64_t f_enc_B, uint8_t * const f_resp_buf_pu8) {

	// protocol: "OEaaaabbbb\r\n"

	// set header bytes:
	f_resp_buf_pu8[0] = 'O';
	f_resp_buf_pu8[1] = 'E';


	// set payload:
	BT_intrprt_conv_float_to_byte_arr((float)f_enc_A, &f_resp_buf_pu8[2]);
	BT_intrprt_conv_float_to_byte_arr((float)f_enc_B, &f_resp_buf_pu8[6]);

	// set footer:
	f_resp_buf_pu8[10] = '\r';
	f_resp_buf_pu8[11] = '\n';


}


static void BT_intrprt_set_general_status_response(
		const float * const f_input_values_fp,
		uint8_t * const f_resp_buf_pu8) {

	// status protocol:
	//		"OS"		header			0:1
	// 		"F0"		float 0			2:5
	// 		"F1"		float 1			6:10
	// 		...			...
	// 		"Fn"		float 			(2+n*4) : (2 + (n + 1) *4)		n = BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE
	// 		\r\n"		footer

	// this function fills the float values into the response buffer

	// set header bytes:
	f_resp_buf_pu8[0] = 'O';
	f_resp_buf_pu8[1] = 'S';

	for(uint8_t i = 0; i < BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE; i++) {
		BT_intrprt_conv_float_to_byte_arr(
				(float)f_input_values_fp[i],
				&f_resp_buf_pu8[(2 + (i * 4))]);
	}

	f_resp_buf_pu8[(2 + (BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE * 4))] = '\r';
	f_resp_buf_pu8[(2 + (BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE * 4)) + 1] = '\n';


}


static void BT_intrprt_set_pos_ori_response(float f_x_pos, float f_y_pos, float f_ori, uint8_t * const f_resp_buf_pu8) {
	// protocol: "OExxxxyyyyoooo\r\n"

	// set header bytes:
	f_resp_buf_pu8[0] = 'O';
	f_resp_buf_pu8[1] = 'P';


	// set payload:
	BT_intrprt_conv_float_to_byte_arr(f_x_pos, &f_resp_buf_pu8[2]);
	BT_intrprt_conv_float_to_byte_arr(f_y_pos, &f_resp_buf_pu8[6]);
	BT_intrprt_conv_float_to_byte_arr(f_ori, &f_resp_buf_pu8[10]);

	// set footer:
	f_resp_buf_pu8[14] = '\r';
	f_resp_buf_pu8[15] = '\n';

}



static void BT_intrprt_command_interpreter(char * f_cmd_buff) {

	if(strcmp(f_cmd_buff, BT_INTRPRT_COMMAND_KEY_MOTOR_ALL_ON) == 0) {
		// turn on all motors:
		mot_ctrl_SetDuty_A(60.0f);
		mot_ctrl_SetDuty_B(60.0f);
	}
	else if(strcmp(f_cmd_buff, BT_INTRPRT_COMMAND_KEY_MOTOR_ALL_OFF) == 0) {
		// turn off all motors:
		mot_ctrl_SetDuty_A(0.0f);
		mot_ctrl_SetDuty_B(0.0f);
	}
	else if(strcmp(f_cmd_buff, BT_INTRPRT_COMMAND_KEY_MOTOR_ALL_BACK) == 0) {
		// turn on all motors backward:
		mot_ctrl_SetDuty_A(-60.0f);
		mot_ctrl_SetDuty_B(-60.0f);
	}
	else if(BT_intrprt_check_joystick_data_header_footer(f_cmd_buff)) {

		// get joystick position:
		float l_joystick_position_X = 0, l_joystick_position_Y = 0;
		BT_intrprt_get_convert_joystick_position(
				&f_cmd_buff[2], 			// starting from the 3rd byte
				&l_joystick_position_X,
				&l_joystick_position_Y);

		m_last_joystick_position_X = l_joystick_position_X;
		m_last_joystick_position_Y = l_joystick_position_Y;

		// get config byte:
		uint8_t l_new_config_val = f_cmd_buff[10]; // 10th byte is the config
		config_data_conv_un l_config_conv_un;
		l_config_conv_un.input_byte = l_new_config_val;

		// set the received data:
		motion_set_motion_control_method(l_config_conv_un.config_out.motion_control_method);
		motion_set_new_joystick_data(m_last_joystick_position_X, m_last_joystick_position_Y);


		_BREAKPOINT;

		uint8_t l_response_buffer_pu8[(4 + (BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE * 4))] = {0}; // 4*floats + 4 byte header and footer

		// fetch the data:
		float l_response_data_fp[BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE] = {0};

		// data 0:2: position and orientation:
		odo_get_oszkar_position_orientation(
				&l_response_data_fp[0],			// 0. data: x position
				&l_response_data_fp[1], 		// 1. data: y position
				&l_response_data_fp[2]			// 2. data: orientation
		);

		// data 3: velocity:
		odo_get_oszkar_velocity(
				&l_response_data_fp[3]			// 3. data: velocity
		);

		// data 4:5: angular velocity A, angular velocity B:
		odo_get_oszkar_filtered_angular_velocities(
				&l_response_data_fp[4],
				&l_response_data_fp[5]
		);


		// data 6:7: speed_setpointA, speed_setpointB:
		// todo...
		mot_ctrl_get_motor_setpoints(
				&l_response_data_fp[6],
				&l_response_data_fp[7]
		);


		// data 8:
		odo_get_elapsed_time_ms(
				&l_response_data_fp[8]			// 8. data: elapsed time
		);

		// data 9: battery voltage...
		// todo...

		BT_intrprt_set_general_status_response(
				l_response_data_fp, 				// array containing response data
				l_response_buffer_pu8				// bluetooth Tx buffer
		);


		// wait...
		//calc_time_Delay(1.0f);

		// send data:
		bluetooth_conn_send_data_IT(
				l_response_buffer_pu8,
				(4 + (BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE * 4)));

	}
	else {
		// unknown command received, send back error flag:
		//bluetooth_conn_send_data(BR_INTRPRT_COMMAND_UNKNOWN_CMD_RESPONSE, 6);
	}

}



void BT_intrprt_check_for_new_msg(void) {

	if(bluetooth_conn_get_new_msg_flag()) { // if new message arrived

		// Rx data: raise test pin for runtime measurement:
		//HAL_GPIO_WritePin(TEST_PIN_GPIO_Port, TEST_PIN_Pin, SET);

		// clear the interrupt flag
		bluetooth_conn_clear_new_msg_flag();


		// clear local rx buffer
		memset(m_new_msg_buff_cp, '\0', sizeof(char)*16);
		// get the data: create a local copy to avoid any overwrite issues
		// because of use of the pointer
		memcpy(	m_new_msg_buff_cp,
				bluetooth_conn_get_rx_data_buff_cp(),
				sizeof(char)*16);

		BT_intrprt_command_interpreter(m_new_msg_buff_cp);

		// reset test pin for bluetooth communication time measurement:
		//HAL_GPIO_WritePin(TEST_PIN_GPIO_Port, TEST_PIN_Pin, RESET);

	}

}
