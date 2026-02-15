/*
 * oszkar_gyroscope.c
 *
 *  Created on: Mar 20, 2024
 *      Author: papad
 */
#include "oszkar_gyroscope.h"
#include "oszkar_calc_time.h"


#define GYRO_I2C_SLAVE_ADDRESS 				((uint8_t)0x68)
#define GYRO_DATA_REGISTER_START_ADDRESS 	((uint8_t) 0x3B)





// local variables
static I2C_HandleTypeDef * m_i2c_handle_sp = NULL;
static gyro_data_st m_gyro_measurement_results_s = { 0 };


static HAL_StatusTypeDef gyro_write_data(const uint8_t * const f_tx_data_pu8, uint8_t f_byte_num_u8) {
    HAL_StatusTypeDef res = HAL_I2C_Master_Transmit(
    		m_i2c_handle_sp, 				// I2C handler
			GYRO_I2C_SLAVE_ADDRESS << 1, 	// device address
			f_tx_data_pu8, f_byte_num_u8, 	// bytes of data
			HAL_MAX_DELAY); 				// max delay
}


static HAL_StatusTypeDef gyro_trigger_read_register(uint8_t f_register_address_u8) {
	return HAL_I2C_Master_Transmit(
			m_i2c_handle_sp,
			GYRO_I2C_SLAVE_ADDRESS << 1,
			&f_register_address_u8, 1,
			HAL_MAX_DELAY);
}

static HAL_StatusTypeDef gyro_read_single_data(uint8_t * const f_rx_buf_pu8) {
	// can ONLY be called after a trigger read call
	return HAL_I2C_Master_Receive(
			m_i2c_handle_sp,
			GYRO_I2C_SLAVE_ADDRESS << 1,
			f_rx_buf_pu8, 1,
			HAL_MAX_DELAY);
}


static HAL_StatusTypeDef gyro_read_burst_data(
		uint8_t * const f_rx_burst_buf_pu8,
		uint8_t f_num_of_bytes_u8) {

	return HAL_I2C_Master_Receive(
			m_i2c_handle_sp,
			GYRO_I2C_SLAVE_ADDRESS << 1,
			f_rx_burst_buf_pu8, f_num_of_bytes_u8,
			HAL_MAX_DELAY);

}


static HAL_StatusTypeDef gyro_get_X_accel(int16_t * const f_x_accel_val_s16) {
	uint8_t l_res_high_byte_u8 = 0;
	uint8_t l_res_low_byte_u8 = 0;


	HAL_StatusTypeDef stat_trig1 = gyro_trigger_read_register(0x3B /* todo define */ );
	HAL_StatusTypeDef stat_read1 = gyro_read_single_data(&l_res_high_byte_u8);

	HAL_StatusTypeDef stat_trig2 = gyro_trigger_read_register(0x3C);
	HAL_StatusTypeDef stat_read2 = gyro_read_single_data(&l_res_low_byte_u8);

	* f_x_accel_val_s16 = ((int16_t)( (((uint16_t)l_res_high_byte_u8) << 8)
			| ((uint16_t)l_res_low_byte_u8)));

	return (stat_trig1 | stat_read1 | stat_trig2 | stat_read2);

}

static HAL_StatusTypeDef gyro_get_temperature(int16_t * const f_temperature_val_s16) {
	uint8_t l_res_high_byte_u8 = 0;
	uint8_t l_res_low_byte_u8 = 0;


	HAL_StatusTypeDef stat_trig1 = gyro_trigger_read_register(0x41 /* todo define */ );
	HAL_StatusTypeDef stat_read1 = gyro_read_single_data(&l_res_high_byte_u8);

	HAL_StatusTypeDef stat_trig2 = gyro_trigger_read_register(0x42);
	HAL_StatusTypeDef stat_read2 = gyro_read_single_data(&l_res_low_byte_u8);

	* f_temperature_val_s16 = ((int16_t)( (((uint16_t)l_res_high_byte_u8) << 8)
			| ((uint16_t)l_res_low_byte_u8)));

	return (stat_trig1 | stat_read1 | stat_trig2 | stat_read2);
}


static HAL_StatusTypeDef gyro_get_all_data_burst(void) {

	// trigger buffer read from data start address:
	HAL_StatusTypeDef stat_trig1
			= gyro_trigger_read_register(GYRO_DATA_REGISTER_START_ADDRESS);

	// rx buffer:
	uint8_t l_rx_burst_data_buffer_pu8[14] = {0}; // x-y-z accel + rot + temp (each on two bytes)

	// read in burst mode 14 bytes of data:
	HAL_StatusTypeDef stat_burst_read
			= gyro_read_burst_data(l_rx_burst_data_buffer_pu8, 14);


	// convert received data to measurement values:

	// --- X-accel ---
	int16_t l_x_accel_val = ((int16_t)(
			(((uint16_t)l_rx_burst_data_buffer_pu8[0]) << 8) 	// X-accel high byte
			| ((uint16_t)l_rx_burst_data_buffer_pu8[1])));		// X-accel low byte

	m_gyro_measurement_results_s.accel_X_f = ((float)l_x_accel_val) / 8192.0f; // todo: define in a look-up-table



	// --- Y-accel ---
	int16_t l_y_accel_val = ((int16_t)(
			(((uint16_t)l_rx_burst_data_buffer_pu8[2]) << 8) 	// Y-accel high byte
			| ((uint16_t)l_rx_burst_data_buffer_pu8[3])));		// Y-accel low byte

	m_gyro_measurement_results_s.accel_Y_f = ((float)l_y_accel_val) / 8192.0f; // todo: define in a look-up-table



	// --- Z-accel ---
	int16_t l_z_accel_val = ((int16_t)(
			(((uint16_t)l_rx_burst_data_buffer_pu8[4]) << 8) 	// Y-accel high byte
			| ((uint16_t)l_rx_burst_data_buffer_pu8[5])));		// Y-accel low byte

	m_gyro_measurement_results_s.accel_Z_f = ((float)l_z_accel_val) / 8192.0f; // todo: define in a look-up-table


	// --- temperature ---
	int16_t l_temperature = ((int16_t)(
			(((uint16_t)l_rx_burst_data_buffer_pu8[6]) << 8)
			| ((uint16_t)l_rx_burst_data_buffer_pu8[7])));

	m_gyro_measurement_results_s.temperature = ((float)l_temperature) / 340.0f + 36.53f;


	_BREAKPOINT;

	return 0;
}



// global functions:

void gyro_init(const I2C_HandleTypeDef * const f_i2c_sp) {
	m_i2c_handle_sp = f_i2c_sp;


	// wake up from sleep mode:

	// write 0 into the 0x6B register
	uint8_t l_tx_data_buff[2] = { 0x6B, 0x00 };

	// start transmission:
    HAL_StatusTypeDef res = gyro_write_data(l_tx_data_buff, 2);

    if(res != HAL_OK) {
    	_BREAKPOINT;
    }


    // give some time to set up
    calc_time_Delay(10);

    // set the ACCEL_CONFIG (0x1C) register's AFS_SEL bits [4:3]
    // AFS_SEL 		Full Scale Range 	LSB Sensitivity (LSB / g)
    // 0  			2g 					16384
    // 1  			4g 					8192
    // 2  			8g 					4096
    // 3  			16g 				2048

    uint8_t l_accel_config_reg_pu8[2] = {
    		0x1C, 		// register address
			1 << 3 		// write 1 into the 3rd bit
    };

    res = gyro_write_data(l_accel_config_reg_pu8, 2);

    res = gyro_trigger_read_register(l_accel_config_reg_pu8[0]);

    uint8_t reg_data = 0;
    res = gyro_read_single_data(&reg_data);

    _BREAKPOINT;

}


void gyro_start_measurement(void) {
	if(m_i2c_handle_sp == NULL) {
		return;
	}

	int16_t l_x_accel_data = 0;

	HAL_StatusTypeDef res = gyro_get_X_accel(&l_x_accel_data);

	int16_t l_temperature_data_s16 = 0;
	res = gyro_get_temperature(&l_temperature_data_s16);

	float l_temperature_val_degC = ((float)l_temperature_data_s16) / 340.0f + 36.53f;


	res = gyro_get_all_data_burst();

	_BREAKPOINT;


}
