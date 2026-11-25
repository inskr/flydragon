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
#include "IIC.h"
#include "mpu6050.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "pid.h"
#include "remote.h"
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
	// Attitude angles from DMP (degrees)
	float pitch, roll, yaw;
	
	// Accelerometer raw data
	short aacx, aacy, aacz;
	
	// Gyroscope raw data
	short gyrox, gyroy, gyroz;
	
	// Remote control data received via NRF24L01 (4 channels: throttle, roll, pitch, yaw)
	volatile uint16_t received_data[4];
	
	// PID parameters received via NRF24L01 (18 parameters)
	float received_pid_data[18] ;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static float dtMeasure(void);


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
	uint8_t  tmp_buf[33] = {0};          /* 上电先清零，防止用栈垃圾算油门（方案 9.2） */
	uint32_t last_slow_ms = 0;           /* 10Hz 慢任务的时间戳 */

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
	
	// Initialize PID controllers
	remoteInit();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		HAL_Delay(10);

		/* 只在收到新包时解析；没收到就保持上一包，从来没有包时 rc_valid=0，电机不会转（方案 9.2） */
		if (NRF24L01_RxPacket(tmp_buf) == 0)
		{
			remoteParse(tmp_buf);
		}

		/* 只取一次姿态，不再 while 死等；数据断了由 remote.c 的失效保护停机（方案 9.3.3） */
		if (mpu_dmp_get_data(&pitch, &roll, &yaw) == 0)
		{
			remoteNotifyImu();
		}

		/* 原始数据：内环角速度用（方案 9.3.5 之后可以换成 FIFO 里的 cal gyro） */
		MPU_Get_Accelerometer(&aacx, &aacy, &aacz);
		MPU_Get_Gyroscope(&gyrox, &gyroy, &gyroz);

		/* 10Hz 慢任务：解锁状态机 */
		if ((uint32_t)(HAL_GetTick() - last_slow_ms) >= 100)
		{
			last_slow_ms = HAL_GetTick();
			stateTask();
		}

		/* PID 解算与输出 */
		remoteMath(dtMeasure());
		motorControl();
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
