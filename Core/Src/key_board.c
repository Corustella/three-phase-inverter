/*
 * key_board.c
 *
 *  Created on: Jun 29, 2025
 *      Author: Administrator
 */
#include "key_board.h"

static void Key_SetAllRowsLow(void)
{
	GPIOE->BSRR = (GPIO_PIN_1 | GPIO_PIN_3 | GPIO_PIN_4) << 16;
	GPIOD->BSRR = GPIO_PIN_11 << 16;
}

void Key_init(void)
{
	Key_SetAllRowsLow();
}

int Read_Key(void)
{
	static GPIO_TypeDef *const row_port[4] = {GPIOE, GPIOE, GPIOE, GPIOD};
	static const uint16_t row_pin[4] = {
		GPIO_PIN_1, GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_11
	};
	static const uint16_t col_pin[4] = {
		GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_7, GPIO_PIN_10
	};
	uint32_t columns;
	int row;
	int col;

	for (row = 0; row < 4; ++row)
	{
		Key_SetAllRowsLow();
		row_port[row]->BSRR = row_pin[row];

		/* GPIO建立时间远小于1 us，短暂NOP即可，避免后台扫描阻塞。 */
		__NOP();
		__NOP();
		columns = GPIOD->IDR;

		for (col = 0; col < 4; ++col)
		{
			if ((columns & col_pin[col]) != 0U)
			{
				Key_SetAllRowsLow();
				return row * 4 + col + 1;
			}
		}
	}

	Key_SetAllRowsLow();
	return 0;
}


