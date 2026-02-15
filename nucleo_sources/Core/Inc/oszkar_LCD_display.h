/*
 * nucleo_watering_led_display.h
 *
 *  Created on: 2024. jan. 8.
 *      Author: papad
 */

#ifndef INC_OSZKAR_LCD_DISPLAY_H_
#define INC_OSZKAR_LCD_DISPLAY_H_


#include "main.h"

void LCD_display_update(void);
void LCD_display_set_lines(char * f_new_first_line_cp, char * f_new_second_line_cp);

void lcd_write_nibble(uint8_t nibble, uint8_t rs);
void lcd_send_cmd(uint8_t cmd);
void lcd_send_data(uint8_t data);



void lcd_init();
void lcd_write_string(char *str);
void lcd_set_cursor(uint8_t row, uint8_t column);
void lcd_clear(void);
void lcd_backlight(uint8_t state);
uint8_t lcd_get_error_flag(void);

#endif /* INC_OSZKAR_LCD_DISPLAY_H_ */
