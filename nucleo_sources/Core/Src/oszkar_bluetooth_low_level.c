/*
 * nucleo_watering_bluetooth.c
 *
 *  Created on: Jan 31, 2024
 *      Author: papad
 */
#include <oszkar_bluetooth_low_level.h>
#include <string.h>

#define BT_CONN_MAX_TX_MSG_LEN		0xFF


// UART handlers:
static UART_HandleTypeDef * m_BT_uart_Tx_hdl_sp;
static UART_HandleTypeDef * m_BT_uart_Rx_hdl_sp;

// interrupt mode Tx buffers:
static uint8_t m_Tx_ongoing_flag_u8 = 0;
static uint8_t m_Tx_temp_buffer_pu8[BT_CONN_MAX_TX_MSG_LEN] = {0};
static uint8_t m_Tx_msg_lenght_u8 = 0;
static uint8_t m_Tx_byte_counter_u8 = 0;


// Rx message flag:
static uint8_t m_new_msg_flag = 0;
// Rx message data buffers:
static uint8_t recv_char;
char m_rx_temp_data_buf[16] = {0};
char m_rx_cplt_data_buf[16] = {0};
static int i=0;



static void bluetooth_conn_single_byte_Tx(void) {
	/* note:
	 * this byte-by-byte sending mode was neccessary because
	 * when larger amount of data was sent out, some bytes
	 * were randomly overwritten mostly at the end of the stream
	 * */


	if(m_Tx_byte_counter_u8 >= m_Tx_msg_lenght_u8) {
		// transaction done, reset everything:
		// buffer:
		memset(m_Tx_temp_buffer_pu8, 0, BT_CONN_MAX_TX_MSG_LEN);
		// counter:
		m_Tx_msg_lenght_u8 = 0;
		// flag:
		m_Tx_ongoing_flag_u8 = 0;
		return;
	}

	// transaction still ongoing: send the actual byte:
	uint8_t res = HAL_UART_Transmit_IT(
			m_BT_uart_Tx_hdl_sp,
			&m_Tx_temp_buffer_pu8[m_Tx_byte_counter_u8],
			1							// send a single byte
	);

	// set the counter to the next byte:
	m_Tx_byte_counter_u8++;
}


void bluetooth_conn_init(UART_HandleTypeDef * f_tx_hdl, UART_HandleTypeDef * f_rx_hdl) {
	m_BT_uart_Tx_hdl_sp = f_tx_hdl;
	m_BT_uart_Rx_hdl_sp = f_rx_hdl;


	// start receiving:
	HAL_StatusTypeDef res = HAL_UART_Receive_IT(m_BT_uart_Rx_hdl_sp, &recv_char, 1);

	if(res != HAL_OK) {
		_BREAKPOINT;
	}

}


uint8_t bluetooth_conn_get_new_msg_flag(void) {
	return m_new_msg_flag;
}

void bluetooth_conn_clear_new_msg_flag( void ) {
	m_new_msg_flag = 0;
}

char * bluetooth_conn_get_rx_data_buff_cp(void) {
	return m_rx_cplt_data_buf;
}

uint8_t bluetooth_conn_send_data(uint8_t * const f_tx_data_buff_pu8, uint8_t f_num_of_bytes_u8) {
	if(m_BT_uart_Tx_hdl_sp != NULL) {
		//HAL_GPIO_WritePin(TEST_PIN_GPIO_Port, TEST_PIN_Pin, SET);
		uint8_t res = HAL_UART_Transmit(m_BT_uart_Tx_hdl_sp, f_tx_data_buff_pu8, f_num_of_bytes_u8, HAL_MAX_DELAY);

		//uint8_t res = HAL_UART_Transmit_IT(m_BT_uart_Tx_hdl_sp, f_tx_data_buff_pu8, f_num_of_bytes_u8);

		//uint8_t res = HAL_UART_Transmit_DMA(m_BT_uart_Tx_hdl_sp, f_tx_data_buff_pu8, f_num_of_bytes_u8);

		//HAL_GPIO_WritePin(TEST_PIN_GPIO_Port, TEST_PIN_Pin, RESET);
		return res;

	}

	return HAL_ERROR;

}


// this function sends out the data byte-by-byte using UART in interrupt mode:
uint8_t bluetooth_conn_send_data_IT(uint8_t * const f_tx_data_buff_pu8, uint8_t f_num_of_bytes_u8) {

	// avoid overflow:
	if(f_num_of_bytes_u8 >= BT_CONN_MAX_TX_MSG_LEN) {
		return HAL_ERROR;
	}

	// supress new message if transaction is ongoing:
	if(m_Tx_ongoing_flag_u8 == 1) {
		return HAL_BUSY;
	}

	// save the buffer and number of bytes to be sent:
	memcpy(m_Tx_temp_buffer_pu8, f_tx_data_buff_pu8, f_num_of_bytes_u8);
	m_Tx_msg_lenght_u8 = f_num_of_bytes_u8;
	m_Tx_byte_counter_u8 = 0;

	// raise flag:
	m_Tx_ongoing_flag_u8 = 1;

	// trigger the first transaction:
	bluetooth_conn_single_byte_Tx();
}



void bluetooth_conn_uart_RTx_intr_hdl(UART_HandleTypeDef * huart) {

	if(huart == m_BT_uart_Rx_hdl_sp) {
		if(m_BT_uart_Rx_hdl_sp->ErrorCode) {
			// Rx error handling here
			_BREAKPOINT;

		}

		// interrupt on the Rx line
		m_rx_temp_data_buf[i] = recv_char;

		// end of package condition:
		uint8_t l_end_of_rx_condition = (recv_char == '\n');

		// receicving a command that could contain \n:
		if(m_rx_temp_data_buf[0] == 'O'
			&& m_rx_temp_data_buf[1] == 'J') {

			// do not check \n while in the payload:
			if(l_end_of_rx_condition
					&& i < 10 ) {
				// the payload end at the 10th byte

				l_end_of_rx_condition = 0;
			}

		}

		i++;
		if(i >= 16) {
			i = 0;
		}

		if(l_end_of_rx_condition) {
			memset(m_rx_cplt_data_buf, '\0', sizeof(char)*16);
			memcpy(m_rx_cplt_data_buf, m_rx_temp_data_buf, sizeof(char)*(i - 2)); // remove end line and return characters

			memset(m_rx_temp_data_buf, '\0', sizeof(char)*16);

			i = 0; // clear buffer index

			m_new_msg_flag = 1; // raise new message flag
		}



		// restart non blocking receiving mode
		HAL_StatusTypeDef res = HAL_UART_Receive_IT(m_BT_uart_Rx_hdl_sp, &recv_char, 1);
		if(res != HAL_OK) {
			_BREAKPOINT;
		}
	}
	else if (huart == m_BT_uart_Tx_hdl_sp) {
		// interrupt on Tx line: transaction done
		if(m_Tx_ongoing_flag_u8) {
			bluetooth_conn_single_byte_Tx();
		}

		_BREAKPOINT;


	}
	else {
		// should not get here
	}


}
