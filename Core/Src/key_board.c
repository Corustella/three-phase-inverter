/*
 * key_board.c
 *
 *  Created on: Jun 29, 2025
 *      Author: Administrator
 */
#include"key_board.h"
int keyrow;
void Key_init(void)
{
	keyrow = 0x01;
}
int Read_Key(void)
{
	int keycolumn[4]={};
	int button_down=0,keydat=0, key_value=0;

	if (keyrow == 0x08)
		keyrow = 0x01;
	else
		keyrow = keyrow << 1;
	switch (keyrow)
	{
	case 0x01:GPIOD->BSRR = GPIO_PIN_11 << 16;HAL_Delay(0);GPIOE->BSRR = GPIO_PIN_1;break;
	case 0x02:GPIOE->BSRR = GPIO_PIN_1 << 16;HAL_Delay(0);GPIOE->BSRR = GPIO_PIN_3;break;
	case 0x04:GPIOE->BSRR = GPIO_PIN_3 << 16;HAL_Delay(0);GPIOE->BSRR = GPIO_PIN_4;break;
	case 0x08:GPIOE->BSRR = GPIO_PIN_4 << 16;HAL_Delay(0);GPIOD->BSRR = GPIO_PIN_11;break;
	default:;
	}
	HAL_Delay(1);

	keycolumn[0] = (GPIOD->IDR & GPIO_PIN_3) ? 1 : 0;
	keycolumn[1] = (GPIOD->IDR & GPIO_PIN_4) ? 1 : 0;
	keycolumn[2] = (GPIOD->IDR & GPIO_PIN_7) ? 1 : 0;
	keycolumn[3] = (GPIOD->IDR & GPIO_PIN_10) ? 1 : 0;
	button_down = (keycolumn[0]) + (keycolumn[1] << 1) + (keycolumn[2] << 2) + (keycolumn[3] << 3);
	keydat = (keyrow << 4) + button_down;
	//keyboard=0;
	//OLED_ShowNum(64,80,key_value,2,16,1);
	switch (keydat)
	{
	case 0x11:key_value = 1;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x12:key_value = 2;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x14:key_value = 3;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x18:key_value = 4;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x21:key_value = 5;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x22:key_value = 6;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x24:key_value = 7;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x28:key_value = 8;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x41:key_value = 9;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x42:key_value = 10;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x44:key_value = 11;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x48:key_value = 12;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x81:key_value = 13;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x82:key_value = 14;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x84:key_value = 15;OLED_ShowNum(64,80,key_value,2,16,1);break;
	case 0x88:key_value = 16;OLED_ShowNum(64,80,key_value,2,16,1);break;
	default:key_value = 0;break;
	}

	return key_value;
}


