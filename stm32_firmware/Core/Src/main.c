/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include <string.h>

//-----> Include pour le calculateur via Matlab et protocole HIL
#include "Controlleur_HIL.h"
#include "hil_link.h"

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
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* Definitions for Task_Controller */
osThreadId_t Task_ControllerHandle;
const osThreadAttr_t Task_Controller_attributes = {
  .name = "Task_Controller",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

volatile uint8_t pause_timer=0;
volatile uint32_t WCET1,WCET2;
volatile uint8_t flag_WCET=0;

/*----> Variables du protocole et modele HIL */
static uint8_t uart_rx_byte = 0U;
static uint8_t tx_buf[HIL_TX_LEN];
static HIL_Link_t hil = { .mode = HIL_LINK_UART };

volatile uint8_t flag_tx=1;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
void Controller_HIL(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
	// Send the character to ITM canal
	ITM_SendChar(ch);
	return ch;
}



void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance==USART2)
	{
		/* Alimente la machine à états trame (17 octets + CRC-8) avec le tick RTOS */
		HIL_PushByte(&hil, uart_rx_byte, osKernelGetTickCount());
		HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1U);
	}
}


void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance==USART2)
	{
		/* Transmission terminée : autorise la préparation et l'envoi d'une nouvelle trame */
		flag_tx=1;
	}

}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF);

        flag_tx = 1; /* Libérer l'état de transmission pour permettre un nouvel envoi */
        HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1U);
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
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  Controlleur_HIL_initialize();
  HAL_TIM_Base_Start_IT(&htim2);
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Task_Controller */
  Task_ControllerHandle = osThreadNew(Controller_HIL, NULL, &Task_Controller_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 8000-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 100-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Led_vert_GPIO_Port, Led_vert_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : Led_vert_Pin */
  GPIO_InitStruct.Pin = Led_vert_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Led_vert_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_Controller_HIL */
/**
  * @brief  Function implementing the Task_Controller thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_Controller_HIL */
void Controller_HIL(void *argument)
{
  /* USER CODE BEGIN 5 */
	uint8_t count_led=0;
	float u_cmd = 0.0f;
	uint8_t status = HIL_STATUS_DEGRADED;

	HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1U);

  /* Infinite loop */
  for(;;)
  {

   /*------> Boucle de contrôle du calculateur -----------*/
   if(pause_timer)
   {
	  pause_timer=0;
	  uint32_t now_ms = osKernelGetTickCount();
	  uint8_t is_safe = (HIL_IsSafe(&hil, now_ms) != 0U) ? 1U : 0U;
	  uint8_t seq_snapshot = hil.seq;

	  /* Valeurs par défaut de repli sécuritaire */
	  u_cmd = 0.0f;
	  status = HIL_STATUS_DEGRADED;

	  /*----> Lecture sûre du vecteur d'état et de la consigne reçus du PC (Script Python) */
	  if (is_safe != 0U)
	  {
		  Controlleur_HIL_U.theta_r   = hil.theta_r;
		  Controlleur_HIL_U.etat_x[0] = hil.etat_x[0];
		  Controlleur_HIL_U.etat_x[1] = hil.etat_x[1];
	  }
	  else
	  {
		  /* Mode repli : consigne et état neutres */
		  Controlleur_HIL_U.theta_r   = 0.0f;
		  Controlleur_HIL_U.etat_x[0] = 0.0f;
		  Controlleur_HIL_U.etat_x[1] = 0.0f;
	  }

	  WCET1=pdMS_TO_TICKS(osKernelGetTickCount()); // Debut commande
//	  /*---> Injection du retardpour le test WCET */
//	  osDelay(4);
	  Controlleur_HIL_step(); //<---------- Calculateur
	  WCET2=pdMS_TO_TICKS(osKernelGetTickCount()); // Fin commande
	  flag_WCET = ((WCET2 - WCET1) <= 2U) ? 1U : 0U;

	  if (is_safe != 0U)
	  {
		  u_cmd = Controlleur_HIL_Y.u_cmd;
		  status = (fabsf(u_cmd) >= 4.99f) ? HIL_STATUS_SAT : HIL_STATUS_NOMINAL;
	  }
	  else
	  {
		  /* Force la commande de repli en cas de timeout (> 50 ms) ou défaut */
		  u_cmd = 0.0f;
		  status = HIL_STATUS_DEGRADED;
	  }

	  /*----> Transmission de la trame complète (13 octets + CRC-8) vers le PC uniquement si TX libre */
	  if(flag_tx != 0U)
	  {
		  uint8_t tx_len = HIL_BuildTxFrame(seq_snapshot, status, now_ms, u_cmd, tx_buf);
		  flag_tx=0U;
		  if (HAL_UART_Transmit_IT(&huart2, tx_buf, tx_len) != HAL_OK)
		  {
			  flag_tx=1U;
		  }
	  }

	  count_led++;

	}



   /*------> Informations pour le débuggage --------*/

	if(count_led >=50) // Affichage après 50 cycles de 10 ms du controleur
	{
		HAL_GPIO_TogglePin(Led_vert_GPIO_Port, Led_vert_Pin);
		iprintf("Tick systeme: %lu ms\r\n\n",osKernelGetTickCount());
		iprintf("Consigne Theta_r = %.3f\r\n",Controlleur_HIL_U.theta_r);
		iprintf("Vecteur d'etat: x1 = %.3f | x2 = %.3f \r\n",Controlleur_HIL_U.etat_x[0], Controlleur_HIL_U.etat_x[1]);
		iprintf("Commande u_cmd = %.3f V (st=0x%02X)\r\n\n",u_cmd, status);

		//-----> Oracle sur le WCET
		if(flag_WCET)
		{
			iprintf("WCET (<= 2ms) : PASS\r\n\n");
		}
		else
		{
			iprintf("WCET (<= 2ms) : FAIL\r\n\n");
		}
		count_led=0;

	}


  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  if (htim->Instance == TIM2)
  {
	  pause_timer=1;
  }

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
#ifdef USE_FULL_ASSERT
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
