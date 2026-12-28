/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "nrf24L01.h"
#include "stdio.h"
#include "mpu6050.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "control.h"
#include "flight_config.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static control_ctx_t control;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static float dtMeasure(void);
static void motorWrite(const int motor[4]);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void motorWrite(const int motor[4])
{
	static const uint32_t channel[4] = {
		TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
	};
	uint8_t i;

	for (i = 0; i < 4; i++)
	{
		int value = flight_clamp_i(motor[i], 0, FLIGHT_PWM_MAX);
		__HAL_TIM_SetCompare(&htim2, channel[i], (uint32_t)value);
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
	uint8_t tmp_buf[33] = {0};
	uint32_t last_slow_ms = 0;
	float pitch = 0.0f;
	float roll = 0.0f;
	float yaw = 0.0f;
	short gyrox = 0;
	short gyroy = 0;
	short gyroz = 0;
	sensor_snapshot_t sensor = {0};
	int motor[4] = {0};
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
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	/* 用 DWT 周期计数器做 dt 的时基（方案 8.5），不需要调试器，软件置 TRCENA 就行 */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;


	// Initialize NRF24L01 wireless module
	NRF24L01_Init();
	while(NRF24L01_Check())
	{
		printf("Hardware error: NRF24L01 module not found\r\n"); 
 		HAL_Delay(1000);
	}
	
	printf("NRF24L01 module hardware check OK\r\n");
	
	// Set NRF24L01 to receiver mode
	NRF24L01_RX_Mode();
	printf("NRF24L01 set to receiver mode\r\n");
	
	// Initialize MPU6050 and DMP (Digital Motion Processor)
	MPU_Init();
	mpu_dmp_init();
	
	control_init(&control);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		HAL_Delay(10);

		if (NRF24L01_RxPacket(tmp_buf) == 0)
		{
			(void)control_on_rc_frame(&control, tmp_buf, HAL_GetTick());
		}

		if (mpu_dmp_get_data(&pitch, &roll, &yaw) == 0)
		{
			sensor.pitch_deg = pitch;
			sensor.roll_deg = roll;
			sensor.yaw_deg = yaw;
			control_on_imu(&control, HAL_GetTick());
		}

		MPU_Get_Gyroscope(&gyrox, &gyroy, &gyroz);
		sensor.gyro_raw[0] = gyrox;
		sensor.gyro_raw[1] = gyroy;
		sensor.gyro_raw[2] = gyroz;

		if ((uint32_t)(HAL_GetTick() - last_slow_ms) >= 100)
		{
			last_slow_ms = HAL_GetTick();
			control_state_task(&control, HAL_GetTick(),
			                   sensor.roll_deg, sensor.pitch_deg);
		}

		{
			float dt = dtMeasure();
			uint32_t now_ms = HAL_GetTick();
			control_step(&control, &sensor, dt, now_ms, motor);
			motorWrite(motor);
		}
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* dt 采样：DWT 的 32 位周期计数器，59.6s 回绕一次，无符号相减自动处理回绕 */
static float dtMeasure(void)
{
	static uint32_t last_cyc = 0;
	uint32_t        now_cyc  = DWT->CYCCNT;
	float           dt       = (float)(now_cyc - last_cyc) / (float)SystemCoreClock;

	last_cyc = now_cyc;

	/* DWT 没起来（CYCCNT 恒为 0）或者循环被长任务打断时，退回标称 10ms */
	if (dt < 0.002f || dt > 0.05f)
	{
		dt = 0.01f;
	}

	return dt;
}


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
