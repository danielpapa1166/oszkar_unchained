/*
 * nucleo_watering_led_display.c
 *
 *  Created on: 2024. jan. 8.
 *      Author: papad
 */


#include "oszkar_LCD_display.h"
#include "oszkar_calc_time.h"
#include <stdint.h>
#include <string.h>


#define LCD_I2C_ADDR 0x27 // I2C address of the PCF8574
#define RS_BIT 0 // Register select bit
#define EN_BIT 2 // Enable bit
#define BL_BIT 3 // Backlight bit
#define D4_BIT 4 // Data 4 bit
#define D5_BIT 5 // Data 5 bit
#define D6_BIT 6 // Data 6 bit
#define D7_BIT 7 // Data 7 bit

#define LCD_ROWS 2 // Number of rows on the LCD
#define LCD_COLS 16 // Number of columns on the LCD


uint8_t backlight_state = 1;
I2C_HandleTypeDef * m_led_disp_i2c_hdl_sp = NULL;
uint8_t m_lcd_error_flag = 0;




char l_displ_first_row[16] = {0};
char l_displ_second_row[16] = {0};



void LCD_display_set_lines(char * f_new_first_line_cp, char * f_new_second_line_cp) {
	memcpy(l_displ_first_row, f_new_first_line_cp, sizeof(char) * 16);
	memcpy(l_displ_second_row, f_new_second_line_cp, sizeof(char) * 16);

}


void LCD_display_update(void) {

	  lcd_clear();
	  lcd_set_cursor(0, 0);
	  lcd_write_string(l_displ_first_row);
	  lcd_set_cursor(1, 0);
	  lcd_write_string(l_displ_second_row);

}





void lcd_write_nibble(uint8_t nibble, uint8_t rs) {

	if(m_led_disp_i2c_hdl_sp == NULL) {
		// avoid using uninitialized I2C handler
		__asm("nop");
		return;
	}

  uint8_t data = nibble << D4_BIT;
  data |= rs << RS_BIT;
  data |= backlight_state << BL_BIT; // Include backlight state in data
  data |= 1 << EN_BIT;
  HAL_StatusTypeDef res1 = HAL_I2C_Master_Transmit(m_led_disp_i2c_hdl_sp, LCD_I2C_ADDR << 1, &data, 1, 100);
  //calc_time_Delay(1);
  data &= ~(1 << EN_BIT);
  HAL_StatusTypeDef res2 = HAL_I2C_Master_Transmit(m_led_disp_i2c_hdl_sp, LCD_I2C_ADDR << 1, &data, 1, 100);

  if((res1 != HAL_OK) || (res2 != HAL_OK)) {
	  m_lcd_error_flag = 1;
  }
  else {
	  m_lcd_error_flag = 0;
  }

}



void lcd_send_cmd(uint8_t cmd) {
  uint8_t upper_nibble = cmd >> 4;
  uint8_t lower_nibble = cmd & 0x0F;
  lcd_write_nibble(upper_nibble, 0);
  lcd_write_nibble(lower_nibble, 0);
  if (cmd == 0x01 || cmd == 0x02) {
    calc_time_Delay(2);
  }
}


void lcd_send_data(uint8_t data) {
  uint8_t upper_nibble = data >> 4;
  uint8_t lower_nibble = data & 0x0F;
  lcd_write_nibble(upper_nibble, 1);
  lcd_write_nibble(lower_nibble, 1);
}



void lcd_init(I2C_HandleTypeDef * f_i2c_hdl_sp) {
	m_led_disp_i2c_hdl_sp = f_i2c_hdl_sp;

  calc_time_Delay(50);
  lcd_write_nibble(0x03, 0);
  calc_time_Delay(5.1);
  lcd_write_nibble(0x03, 0);
  calc_time_Delay(1.1);
  lcd_write_nibble(0x03, 0);
  calc_time_Delay(1.1);
  lcd_write_nibble(0x02, 0);
  lcd_send_cmd(0x28);
  lcd_send_cmd(0x0C);
  lcd_send_cmd(0x06);
  lcd_send_cmd(0x01);
  calc_time_Delay(2);
}



void lcd_write_string(char *str) {
	volatile uint8_t char_cnt_u8 = 0;

	while (*str && (char_cnt_u8 < LCD_COLS)) {
		lcd_send_data(*str++);
		char_cnt_u8++; // avoid character overflow
	}
}



void lcd_set_cursor(uint8_t row, uint8_t column) {
    uint8_t address;
    switch (row) {
        case 0:
            address = 0x00;
            break;
        case 1:
            address = 0x40;
            break;
        default:
            address = 0x00;
    }
    address += column;
    lcd_send_cmd(0x80 | address);
}


void lcd_clear(void) {
	lcd_send_cmd(0x01);
    //calc_time_Delay(1);
}


void lcd_backlight(uint8_t state) {
  if (state) {
    backlight_state = 1;
  } else {
    backlight_state = 0;
  }
}



uint8_t lcd_get_error_flag(void) {
	return m_lcd_error_flag;
}
