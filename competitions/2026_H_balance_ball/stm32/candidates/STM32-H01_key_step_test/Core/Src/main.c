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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "bsp_system.h"
#include "stepmotor.h"
#include <stdlib.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define STEP_TEST_INCREMENT_DEGREES    5.0f
#define STEP_TEST_SOFT_LIMIT_DEGREES  20.0f
#define STEP_TEST_SPEED_RPM           30U
#define STEP_TEST_ACCELERATION         0U
#define STEP_DRIVER_BOOT_DELAY_MS   2000U
#define STEP_LINK_RETRY_DELAY_MS      500U
#define STEP_ENABLE_AFTER_LINK_MS      50U
#define STEP_CONTROL_ACK_TIMEOUT_MS  100U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

Option_t Selected_Option;
Mode_t System_Mode;
static Option_t Last_Option = 0xFF; // 初始化为一个非法值 (比如 255)，确保第一次进入一定会重绘


uint8_t k230_rx_byte;//k230串口数据
uint8_t bule_rx_byte;//蓝牙串口数据

uint8_t Key_num;

volatile uint8_t stepmotor_position_request = 0;
static bool stepmotor_position_waiting = false;
static uint32_t stepmotor_position_request_time = 0U;
static float stepmotor_angle_degrees = 0.0f;
static bool stepmotor_link_ready = false;
static uint32_t stepmotor_link_probe_time = 0U;
static uint32_t stepmotor_link_probe_delay = STEP_DRIVER_BOOT_DELAY_MS;
static HAL_StatusTypeDef stepmotor_enable_status = HAL_ERROR;
static HAL_StatusTypeDef stepmotor_move_status = HAL_ERROR;
static uint32_t stepmotor_enable_time = 0U;
static uint32_t stepmotor_move_time = 0U;
static bool stepmotor_enable_sent = false;
static bool stepmotor_enable_waiting = false;
static bool stepmotor_move_ack_waiting = false;
static bool stepmotor_move_sent = false;
static bool stepmotor_ready = false;
static bool stepmotor_stop_latched = false;
static float stepmotor_test_offset_degrees = 0.0f;
static float stepmotor_last_move_degrees = 0.0f;
static int8_t stepmotor_pending_command = 0;
static char *stepmotor_status_text = "MOTOR:BOOT";

PID_t Pos_PID = {
	.Kp = 0,
	.Ki = 0,
	.Kd = 0,
	
	.OutMin = -1,
	.OutMax = 1,
	
	.ErrorIntMax = 0,
	.ErrorIntMin = 0,
};

StepMotor_t step_motor;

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
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM2_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */

	OLED_Init();
	Key_Init();
	
		//定时器中断开启
	HAL_TIM_Base_Start_IT(&htim2);

	// --- 3. 重新开启 PWM ---
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);

	// --- 4. 强制开启主输出 (MOE) ---
	// 即使 CubeMX 配置了自动开启，这里手动再开一次
	__HAL_TIM_MOE_ENABLE(&htim8);
	
	BuleSerial_StartRx();       //启动接收蓝牙数据                     
	
	HAL_UART_Receive_IT(&huart5, &k230_rx_byte, 1);  // ← 启动接收k230数据
  
	
	StepMotor_Init(&step_motor, &huart3, STEP_MOTOR_DEFAULT_ADDRESS,
	               STEP_MOTOR_DEFAULT_PULSES_PER_REV);
	(void)StepMotor_StartReceive(&step_motor);

	/*
	 * Start with a read-only 0x36 position probe after the driver boot delay.
	 * Only a valid reply proves both UART directions before F3 enable is sent.
	 */
	stepmotor_link_probe_time = HAL_GetTick();

//		/* 3. 反向相对转动 5 度 */
//		StepMotor_MoveRelativeDegrees(&step_motor, -5.0f, 30U, 20U);

//		/* 4. 立即停止 */
//		StepMotor_StopNow(&step_motor);

//		/* 5. 关闭使能 */
//		StepMotor_Enable(&step_motor, false);
  /* USER CODE END 2 */

  /* Infinite loop */
	
  /* USER CODE BEGIN WHILE */
		
  while (1)
  {
		{
			uint8_t response[STEP_MOTOR_RX_FRAME_MAX_LENGTH];
			uint8_t response_length;
			uint8_t key_value;
			int32_t position_units;
			float move_degrees;

			if (!stepmotor_link_ready &&
				!stepmotor_position_waiting &&
				!step_motor.response_ready &&
				((HAL_GetTick() - stepmotor_link_probe_time) >=
				 stepmotor_link_probe_delay)) {
				if (StepMotor_RequestActualPosition(&step_motor) == HAL_OK) {
					stepmotor_position_waiting = true;
					stepmotor_position_request_time = HAL_GetTick();
					stepmotor_status_text = "TX:36";
				} else {
					stepmotor_link_probe_time = HAL_GetTick();
					stepmotor_link_probe_delay = STEP_LINK_RETRY_DELAY_MS;
					stepmotor_status_text = "LINK:TXERR";
				}
			}

			if (stepmotor_link_ready &&
				!stepmotor_enable_sent &&
				((HAL_GetTick() - stepmotor_enable_time) >=
				 STEP_ENABLE_AFTER_LINK_MS)) {
				stepmotor_enable_status =
					StepMotor_Enable(&step_motor, true);
				stepmotor_enable_sent = true;
				stepmotor_enable_time = HAL_GetTick();
				if (stepmotor_enable_status == HAL_OK) {
					stepmotor_enable_waiting = true;
					stepmotor_status_text = "TX:F3";
				} else {
					stepmotor_status_text = "MOTOR:ENERR";
				}
			}

			if (stepmotor_enable_waiting &&
				((HAL_GetTick() - stepmotor_enable_time) >=
				 STEP_CONTROL_ACK_TIMEOUT_MS)) {
				stepmotor_enable_waiting = false;
				stepmotor_status_text = "F3:TO L:OK";
			}

			/*
			 * Key events are generated once on release.
			 * K1: +5 degrees, K2: -5 degrees.
			 * K3 is sampled directly below so STOP does not wait for release.
			 */
			if (!stepmotor_stop_latched &&
				(HAL_GPIO_ReadPin(Key3_GPIO_Port, Key3_Pin) ==
				 GPIO_PIN_RESET)) {
				stepmotor_pending_command = 0;
				stepmotor_move_status = StepMotor_StopNow(&step_motor);
				stepmotor_move_sent = false;
				stepmotor_position_request = 0U;
				stepmotor_stop_latched = true;
				stepmotor_status_text =
					(stepmotor_move_status == HAL_OK) ?
					"MOTOR:STOP" : "MOTOR:TXERR";
			}

			key_value = Key_GetNum();
			if (key_value == 1U) {
				if (stepmotor_stop_latched) {
					stepmotor_status_text = "MOTOR:RESET";
				} else if ((stepmotor_test_offset_degrees +
					 STEP_TEST_INCREMENT_DEGREES) <=
					STEP_TEST_SOFT_LIMIT_DEGREES) {
					stepmotor_pending_command = 1;
					stepmotor_status_text = "MOTOR:+WAIT";
				} else {
					stepmotor_status_text = "MOTOR:LIMIT";
				}
			} else if (key_value == 2U) {
				if (stepmotor_stop_latched) {
					stepmotor_status_text = "MOTOR:RESET";
				} else if ((stepmotor_test_offset_degrees -
					 STEP_TEST_INCREMENT_DEGREES) >=
					-STEP_TEST_SOFT_LIMIT_DEGREES) {
					stepmotor_pending_command = -1;
					stepmotor_status_text = "MOTOR:-WAIT";
				} else {
					stepmotor_status_text = "MOTOR:LIMIT";
				}
			} else if (key_value == 3U) {
				stepmotor_status_text = "MOTOR:STOP";
			}

			/*
			 * Wait for any position response before issuing another motion.
			 * K3 bypasses this queue and sends STOP immediately.
			 */
			if (stepmotor_ready && !stepmotor_stop_latched &&
				(stepmotor_pending_command != 0) &&
				!stepmotor_move_ack_waiting &&
				!stepmotor_position_waiting &&
				!step_motor.response_ready) {
				move_degrees =
					(stepmotor_pending_command > 0) ?
					STEP_TEST_INCREMENT_DEGREES :
					-STEP_TEST_INCREMENT_DEGREES;

				stepmotor_move_status =
					StepMotor_MoveRelativeDegrees(
						&step_motor,
						move_degrees,
						STEP_TEST_SPEED_RPM,
						STEP_TEST_ACCELERATION);
				if (stepmotor_move_status == HAL_OK) {
					stepmotor_last_move_degrees = move_degrees;
					stepmotor_move_time = HAL_GetTick();
					stepmotor_move_ack_waiting = true;
					stepmotor_status_text = "TX:FD";
				} else {
					stepmotor_status_text = "MOTOR:TXERR";
				}
				stepmotor_pending_command = 0;
			}

			if (StepMotor_TakeResponse(&step_motor, response, &response_length)) {
				if (StepMotor_ParseActualPosition(&step_motor, response, response_length,
				                                  &position_units)) {
					stepmotor_angle_degrees =
						StepMotor_PositionUnitsToDegrees(position_units);
					stepmotor_position_waiting = false;
					if (!stepmotor_link_ready) {
						stepmotor_link_ready = true;
						stepmotor_enable_time = HAL_GetTick();
						stepmotor_status_text = "LINK:36-OK";
					}
				} else if ((response_length == 4U) &&
					(response[1] == STEP_MOTOR_COMMAND_ENABLE) &&
					stepmotor_enable_waiting) {
					StepMotor_Response_t enable_response =
						StepMotor_ParseControlResponse(
							&step_motor, response, response_length,
							STEP_MOTOR_COMMAND_ENABLE);

					stepmotor_enable_waiting = false;
					if (enable_response == STEP_MOTOR_RESPONSE_ACK) {
						stepmotor_ready = true;
						stepmotor_status_text = "F3:02 READY";
					} else if (enable_response ==
						STEP_MOTOR_RESPONSE_REJECTED) {
						stepmotor_status_text = "F3:E2 L:OK";
					} else {
						stepmotor_status_text = "F3:EE L:OK";
					}
				} else if ((response_length == 4U) &&
					(response[1] == STEP_MOTOR_COMMAND_POSITION) &&
					stepmotor_move_ack_waiting) {
					StepMotor_Response_t move_response =
						StepMotor_ParseControlResponse(
							&step_motor, response, response_length,
							STEP_MOTOR_COMMAND_POSITION);

					stepmotor_move_ack_waiting = false;
					if ((move_response == STEP_MOTOR_RESPONSE_ACK) ||
						(move_response == STEP_MOTOR_RESPONSE_REACHED)) {
						stepmotor_test_offset_degrees +=
							stepmotor_last_move_degrees;
						stepmotor_move_time = HAL_GetTick();
						stepmotor_move_sent = true;
						stepmotor_status_text =
							(move_response == STEP_MOTOR_RESPONSE_ACK) ?
							"ACK:FD-02" : "ACK:FD-9F";
					} else if (move_response ==
						STEP_MOTOR_RESPONSE_REJECTED) {
						stepmotor_status_text = "ACK:FD-E2";
					} else {
						stepmotor_status_text = "ACK:FD-EE";
					}
				} else if (stepmotor_position_waiting) {
					/* A position request received an invalid response; retry next period. */
					stepmotor_position_waiting = false;
				}
			}

			if (stepmotor_move_ack_waiting &&
				((HAL_GetTick() - stepmotor_move_time) >=
				 STEP_CONTROL_ACK_TIMEOUT_MS)) {
				stepmotor_move_ack_waiting = false;
				stepmotor_status_text = "ACK:FD-TO";
			}

			if (stepmotor_position_waiting &&
				((HAL_GetTick() - stepmotor_position_request_time) >= 50U)) {
				stepmotor_position_waiting = false;
				if (!stepmotor_link_ready) {
					stepmotor_link_probe_time = HAL_GetTick();
					stepmotor_link_probe_delay = STEP_LINK_RETRY_DELAY_MS;
					stepmotor_status_text = "LINK:36-TO";
				}
			}

			if (stepmotor_position_request && stepmotor_move_sent &&
				((HAL_GetTick() - stepmotor_move_time) >= 100U) &&
				!stepmotor_position_waiting &&
				!step_motor.response_ready) {
				stepmotor_position_request = 0U;
				if (StepMotor_RequestActualPosition(&step_motor) == HAL_OK) {
					stepmotor_position_waiting = true;
					stepmotor_position_request_time = HAL_GetTick();
				}
			}

			OLED_ShowString(0, 0, "ANG:", OLED_8X16);
			OLED_ShowFloatNum(40, 0, stepmotor_angle_degrees, 3, 2, OLED_8X16);
			OLED_ClearArea(0, 16, 128, 16);
			OLED_ShowString(0, 16, stepmotor_status_text, OLED_8X16);
			OLED_ShowString(0, 32, "CMD:", OLED_8X16);
			OLED_ShowFloatNum(40, 32, stepmotor_test_offset_degrees,
			                  3, 1, OLED_8X16);
			OLED_ShowString(0, 48, "K1:+ K2:- K3:X", OLED_8X16);
			OLED_Update();
		}
		
		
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

//定时器2的回调函数
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance==TIM2)
    {
		static uint8_t stepmotor_position_tick = 0U;

			Key_Tick();
			Encoder_Tick();
			if (++stepmotor_position_tick >= 100U) {
				stepmotor_position_tick = 0U;
				stepmotor_position_request = 1U;
			}
		}

}
		
//统一串口中断接受

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == UART5) {      // K230
        K230_RxHandler(k230_rx_byte);
        HAL_UART_Receive_IT(&huart5, &k230_rx_byte, 1);
    }
    else if(huart->Instance == USART2) { // 蓝牙
        BlueSerial_RxHandler(bule_rx_byte);
        HAL_UART_Receive_IT(&huart2, &bule_rx_byte, 1);
		}
	else if (huart->Instance == USART3) {
		StepMotor_OnRxComplete(&step_motor);
	}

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
