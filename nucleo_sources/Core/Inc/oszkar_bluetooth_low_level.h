/*
 * nucleo_watering_bluetooth.h
 *
 *  Created on: Jan 31, 2024
 *      Author: papad
 */

#ifndef INC_NUCLEO_WATERING_BLUETOOTH_NUCLEO_WATERING_BLUETOOTH_LOW_LEVEL_H_
#define INC_NUCLEO_WATERING_BLUETOOTH_NUCLEO_WATERING_BLUETOOTH_LOW_LEVEL_H_


#include "main.h"


void 	bluetooth_conn_init					(UART_HandleTypeDef * f_tx_hdl, UART_HandleTypeDef * f_rx_hdl);
uint8_t bluetooth_conn_get_new_msg_flag		(void);
void 	bluetooth_conn_clear_new_msg_flag	(void);
char * 	bluetooth_conn_get_rx_data_buff_cp	(void);
uint8_t bluetooth_conn_send_data			(uint8_t * const f_tx_data_buff_pu8, uint8_t f_num_of_bytes_u8);
uint8_t bluetooth_conn_send_data_IT			(uint8_t * const f_tx_data_buff_pu8, uint8_t f_num_of_bytes_u8);
void 	bluetooth_conn_uart_RTx_intr_hdl	(UART_HandleTypeDef * huart);




#endif /* INC_NUCLEO_WATERING_BLUETOOTH_NUCLEO_WATERING_BLUETOOTH_LOW_LEVEL_H_ */
