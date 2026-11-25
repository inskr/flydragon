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
	uint8_t tmp_buf[33];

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
		HAL_Delay(10); // Control loop delay (Note: Should be replaced with timer interrupt for better real-time performance)
    
		// Receive data from NRF24L01
		if( 0 == NRF24L01_RxPacket(tmp_buf) )
		{
			tmp_buf[32] = 0; // String terminator
			printf("NRF24L01 module received data: %s\r\n", tmp_buf);
		}
		
		// Parse received data: Convert 2 bytes to 1 16-bit value for each channel
		received_data[0] = (tmp_buf[0]<<8) | tmp_buf[1]; // Throttle channel
		received_data[1] = (tmp_buf[2]<<8) | tmp_buf[3]; // Roll channel
		received_data[2] = (tmp_buf[4]<<8) | tmp_buf[5]; // Pitch channel
		received_data[3] = (tmp_buf[6]<<8) | tmp_buf[7]; // Yaw channel

		// Parse PID parameters (each parameter is divided by 10.0 to get float value)
		received_pid_data[0] = tmp_buf[8]/10.0;  // Inner loop Kp
		received_pid_data[1] = tmp_buf[9]/10.0;  // Inner loop Ki
		received_pid_data[2] = tmp_buf[10]/10.0; // Inner loop Kd
		received_pid_data[3] = tmp_buf[11]/10.0; // Outer loop Kp
		received_pid_data[4] = tmp_buf[12]/10.0; // Outer loop Ki
		received_pid_data[5] = tmp_buf[13]/10.0; // Outer loop Kd
		
		// Read attitude angles from DMP (must use while loop to ensure successful reading)
		while(mpu_dmp_get_data(&pitch, &roll, &yaw))
		{
			// Wait for DMP data ready
		}
		
		// Read accelerometer and gyroscope raw data
		MPU_Get_Accelerometer(&aacx, &aacy, &aacz); // Get accelerometer raw data
		MPU_Get_Gyroscope(&gyrox, &gyroy, &gyroz);  // Get gyroscope raw data
		
		// Uncomment for debugging: Print attitude angles every 1 second
		// printf("Roll:%.1f deg  Pitch:%.1f deg  Yaw:%.1f deg\r\n", roll, pitch, yaw);
				
		// Execute PID control algorithm
		remoteMath();
		
		// Motor mixing control and output PWM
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
