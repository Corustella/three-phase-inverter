/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "oled.h"
#include"key_board.h"
#include"../../icode/spwm/spwm.h"
#include"../../icode/lcd/lcd.h"
#include"../../icode/my_adc/my_adc.h"
#include"../../icode/my_adc/my_clock.h"
#include"../../icode/PLL/PLL.h"
#include"../../icode/PLL/pid.h"
#include"../../icode/my_define/my_extern_define.h"
#include"math.h"
#include"../../icode/begin_dcac/begin_dcac.h"
#include <stdint.h>
#include <stdbool.h>
#include"../../icode/PLL/pi.h"
#include"../../icode/PLL/my_value_set/my_value_set.h"
#include"../../icode/PWM_OUT/PWM_OUT.h"
#include"../../icode/system_control/system_control.h"
#include"../../icode/spwm/spwm.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
int flag1=0;
int key_value=0;
int M=0;
volatile uint16_t adc_V[ADC_CHANNEL_COUNT];
int anjian=0,f=50;
int anjiandcac=0;
int mode=0;
float COS;
int adc_V1[400]={0};
float my ,wu=0,p;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim==&htim4)
	{
		Clock_Timer();
		ADC_DAC_get_and_show2();
		if(mode==0)
		{

		}
		COS=(bob+1.5)/3.3f*4095;
		HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, COS);
		begin_dcac();
		pidcac();
		spwm_nibian();
		//kongjianshiliangnibian();
	    PWM_Output();
	}
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_SPI2_Init();
  MX_SPI3_Init();
  MX_DAC_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(200);
  HAL_TIM_Base_Start_IT(&htim4);
  HAL_ADC_Start_DMA(&hadc1,(uint32_t*)adc_V,ADC_CHANNEL_COUNT);
  OLED_Init();
  OLED_ColorTurn(0);
  OLED_DisplayTurn(0);
  OLED_Clear();
  OLED_Refresh();
  Key_init();
  PID_init(&PLL,0.8,20,0,3.1416,-3.1416,0,50e-6);
  get_sin_tab1(400,800);
  HAL_DAC_Start(&hdac,DAC_CHANNEL_1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  flag1=Read_Key();
	 	  if(flag1!=0)
	 	 		 	  {

	 	 		         if(flag1==10)
	 	 		         {
	 	 		           anjian=1;
	 	 		         }
	 	 		         if(flag1==7)
	 	 		         {
	 	 		        	 f=f+1;
	 	 		        	if(f>100)
	 	 		        	f=100;
	 	 		         }
	 	 		         if(flag1==6)
	 	 		         {
	 	 		        	mode=1;
	 	 		        	f=50;
	 	 		         }
	 	 		         if(flag1==15)
	 	 		         {
	 	 		        	 anjiandcac=1;
	 	 		         }
	 	 		        if(flag1==14)
	 	 		      	 {
	 	 		      	   f=f-1;
	 	 		      	 if(f<20)
	 	 		      	 f=20;
	 	 		      	 		         }
	 	 		 	  }
	 	  HAL_Delay(100);
	 	  while(Read_Key()!=0)
	 	  {

	 	  }
	 	  HAL_Delay(100);
	 	  OLED_ShowString(0,32,"anjiandcac:",8,1);
	 	  OLED_ShowNum(64,32,anjiandcac,2,8,1);
	 	  OLED_ShowString(0,40,"mode:",8,1);
	      OLED_ShowNum(64,40,mode,2,8,1);
	 	  OLED_ShowString(0,48,"anjian:",8,1);
	 	  OLED_ShowNum(64,48,anjian,2,8,1);
	 	  OLED_ShowString(0,56,"flag_Start",8,1);
	 	  OLED_ShowNum(90,56,flag_Start_Running,2,8,1);
		  OLED_Refresh();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
