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
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "commander.h"
#include "controller_config.h"
#include "node_profiles.h"
#include "motor_control.h"
#include "board.h"
#include "powerstage.h"
#include "motor_control_faults.h"

#if defined(USE_CAN_INTERFACE)

  #include "can_interface.h"

#endif

#if defined(TEST_MODE)

  #include "motor_alignment.h"
  #include "stdio.h"

#endif


// #include "encoder_incremental.h"
// #include "math_consts.h"

// #ifndef __FAST_MATH__
//   #error "FAST_MATH must be enabled in the project settings"
// #endif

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

#if defined(USE_CAN_INTERFACE)

  extern volatile bool g_can_heartbeat_flag;
  extern volatile bool g_can_telemetry_flag;
  extern volatile bool g_can_cmd_received_flag;

#endif

#if defined(USE_CMD_INTERFACE)

  extern volatile bool g_cmd_flag;

#endif

BoardHandleTypeDef board = {
  .type                 = BOARD_DRV8353,
  .powerstage.pwm_mode  = POWERSTAGE_PWM_MODE_3PWM,
  .htim_pwm             = &htim1,
  .htim_speed           = &htim2,
  .htim_enc             = &htim3,
  .htim_slow_loop       = &htim4,
  .htim_pos             = &htim5,
  .hadc_currA           = (ADC_InjectedChannel_t){.hadc = &hadc1, .rank = ADC_INJECTED_RANK_1},
  .hadc_currB           = (ADC_InjectedChannel_t){.hadc = &hadc2, .rank = ADC_INJECTED_RANK_2},
  .hadc_vdc             = &hadc2,
  .hspi_drv             = &hspi2, 
  .hspi_enc             = &hspi3,
  .huart_com            = &huart3,
  .htim_brake_chopper   = &htim8,
  .encoder_type         = ENCODER_INCREMENTAL,
};

#if defined(USE_CAN_INTERFACE)

  static CAN_Slave_Callbacks_t can_callbacks =
  {
      .start = MotorControl_Start,
      .stop = MotorControl_Stop,
      .calibrate = MotorControl_RequestCalibration,

      .set_speed = MotorControl_SetSpeed,
      .set_torque = MotorControl_SetTorque_Iq,
      .set_torque_nm = MotorControl_SetTorque_Nm,

      .reboot = MotorControl_Reboot,

      .get_heartbeat = MotorControl_GetCANHeartbeat,
      .get_telemetry = MotorControl_GetCANTelemetry,

      .clear_faults = MotorControl_ClearFaults,

      .get_faults = MotorControl_GetCurrentFaults,

      .set_speed_limit = MotorControl_SetSpeedLimit,
      .set_torque_limit_A = MotorControl_SetTorqueLimit_A,
      .set_torque_limit_Nm = MotorControl_SetTorqueLimit_Nm,

      .set_watchdog_timeout = MotorControl_SetWatchdog,

      .set_param = MotorControl_OnCANSetParam,
      .get_param = MotorControl_OnCANGetParam,
      .config_cmd = MotorControl_OnCANConfigCmd
  };
  
#endif

#if defined(TEST_MODE)

  volatile uint32_t debug_enc_raw_cnt = 0;
  volatile float debug_mech_angle_rad = 0.0f;
  volatile float debug_mech_angle_deg = 0.0f;

  int fault_read_cnt = 0;

#endif  

// TEST END

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

int _write(int file, char *ptr, int len)
{
    uint8_t cr = '\r';
    for (int i = 0; i < len; i++)
    {
        if (ptr[i] == '\n'){
          HAL_UART_Transmit(&huart3, &cr, 1, HAL_MAX_DELAY);
          // ITM_SendChar('\r');
        }
        // ITM_SendChar(ptr[i]);
        HAL_UART_Transmit(&huart3, (uint8_t *)&ptr[i], 1, HAL_MAX_DELAY);
    }
    return len;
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
  MX_TIM1_Init();
  MX_SPI2_Init();
  MX_SPI3_Init();
  MX_ADC1_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_ADC2_Init();
  MX_FDCAN1_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
  
  // Controller initialization BEGIN

  ControllerConfig_Init(NodeProfiles_GetActive());
  board.encoder_type = g_cfg.encoder_type;

  Board_CalibrateADC(&board);

  Board_Init(&board);

  #ifndef TEST_MODE

    MotorControl_Init(&board); // Off during tests

  #endif

  #if defined(USE_CMD_INTERFACE)

    Commander_Init(&board);

  #endif

  #if defined(USE_CAN_INTERFACE)

    MotorControl_RegisterParamResponseCallback(CAN_Slave_SendParamResponse);
    CAN_Slave_Init(&hfdcan1, g_cfg.node_id, &can_callbacks);

  #endif

  // Controller initialization END

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    #if defined(TEST_MODE)
      // TEST BEGIN
      Motor_Motion_Test();
      HAL_Delay(1);

      if (++fault_read_cnt >= 1000) {
          fault_read_cnt = 0;
          PowerStage_CheckFaults(&board.powerstage);
      }

      // debug_enc_raw_cnt = __HAL_TIM_GET_COUNTER(&htim3);
      // debug_mech_angle_rad = EncoderIncremental_GetMechanicalAngle();
      // debug_mech_angle_deg = debug_mech_angle_rad * (180.0f / (float)M_PI);

      // HAL_Delay(5);
    #endif
    
    MotorControl_OnFaultDetected(); // Flagi ustawiane w przerwaniu od TIM1 Break

    MotorControl_Process(); // Obsługa żądań z kontekstu pętli głównej (np. kalibracja / alignment)

    // Obsługa CLI
    #if defined(USE_CMD_INTERFACE)

      if (g_cmd_flag) 
      {
        g_cmd_flag = false;
        Commander_Process();
      }

    #endif

    // Obsługa CAN
    #if defined(USE_CAN_INTERFACE)

      if (g_can_heartbeat_flag) 
      {
          g_can_heartbeat_flag = false;
          if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0)
          {
              CAN_Slave_Heartbeat();
          }
      }
      if (g_can_telemetry_flag) 
      {
          g_can_telemetry_flag = false;
          if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0)
          {
              CAN_Slave_Telemetry();
          }
      }
      if (g_can_cmd_received_flag)
      {
          g_can_cmd_received_flag = false;
          CAN_Slave_PrintLastCommand();
      }

    #endif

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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV8;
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
