/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Production Firmware for Differential-Drive Robot on STM32F401RE
  *                   Features: TB6612FNG Driver, GA12-N20 Quadrature Encoders,
  *                   HC-SR04 Ultrasonic Distance Sensor, Ring-Buffered UART Protocol,
  *                   Automated Hardware Self-Test Suite on Power-On & Blue Button B1.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "encoder.h"
#include "ultrasonic.h"
#include "protocol.h"
#include "ring_buffer.h"
#include "safety_arbitrator.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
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
TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

ring_buffer_t g_uart_rx_rb;
uint8_t g_uart_rx_byte = 0;
uint8_t g_uart6_rx_byte = 0;
robot_command_t g_robot_cmd;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void uart_print(const char *msg);
static void run_hardware_selftest(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void uart_print(const char *msg)
{
  HAL_UART_Transmit(&huart2, (const uint8_t *)msg, (uint16_t)strlen(msg), 200);
}

/**
  * @brief Comprehensive Hardware Diagnostics & Self-Test Suite
  * Runs automatically at boot and whenever User Button B1 is pressed.
  */
static void run_hardware_selftest(void)
{
  char buf[128];

  uart_print("\r\n\r\n=====================================================\r\n");
  uart_print("   AUTONOMOUS ROBOT HARDWARE DIAGNOSTICS & SELF-TEST  \r\n");
  uart_print("=====================================================\r\n");
  uart_print("[CAUTION] Ensure wheels are lifted OFF the ground!\r\n");
  uart_print("[INFO] Starting test sequence in 3 seconds...\r\n");

  /* 3-second visual countdown with blinking LD2 */
  for (int i = 3; i >= 1; i--)
  {
    snprintf(buf, sizeof(buf), "  -> Test starting in %d...\r\n", i);
    uart_print(buf);
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
    HAL_Delay(500);
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    HAL_Delay(500);
  }
  uart_print("  -> STARTING HARDWARE CHECKS NOW!\r\n\r\n");

  /* -----------------------------------------------------------------
   * STEP 1: Ultrasonic HC-SR04 Sensor Check
   * ----------------------------------------------------------------- */
  uart_print("-----------------------------------------------------\r\n");
  uart_print("[TEST 1/4] Ultrasonic HC-SR04 Distance Sensor\r\n");
  float measured_dist = -1.0f;
  for (int retry = 0; retry < 5; retry++)
  {
    measured_dist = ultrasonic_read_distance_cm();
    if (measured_dist > 0.0f)
    {
      break;
    }
    HAL_Delay(60);
  }
  if (measured_dist > 0.0f)
  {
    int w = (int)measured_dist;
    int t = (int)((measured_dist - (float)w) * 10.0f);
    snprintf(buf, sizeof(buf), "  [PASS] Echo received! Distance: %d.%01d cm\r\n", w, t);
    uart_print(buf);
  }
  else
  {
    uart_print("  [WARN] Sensor timeout or no obstacle in range.\r\n");
    uart_print("         Check TRIG (PB8), ECHO (PB9), and 5V VCC power.\r\n");
  }

  /* -----------------------------------------------------------------
   * STEP 2: Left Motor (Channel A) & Left Encoder (TIM3)
   * ----------------------------------------------------------------- */
  uart_print("-----------------------------------------------------\r\n");
  uart_print("[TEST 2/4] Left Motor (Channel A) & Encoder (TIM3)\r\n");
  uart_print("  -> Spinning Left Motor forward at PWM 500 for 1.2s...\r\n");

  encoder_reset();
  motor_set_speeds(500, 0);
  HAL_Delay(1200);
  motor_set_speeds(0, 0);
  HAL_Delay(200);

  encoder_update(1400);
  const encoder_data_t *enc_left = encoder_get_data();
  int32_t left_ticks = enc_left->total_ticks_l;

  if (left_ticks > 15)
  {
    snprintf(buf, sizeof(buf), "  [PASS] Left Motor & Encoder OK! (+%ld ticks detected)\r\n", (long)left_ticks);
    uart_print(buf);
  }
  else if (left_ticks < -15)
  {
    snprintf(buf, sizeof(buf), "  [WARN] Left Motor reversed (%ld ticks). Swap AO1/AO2 if needed.\r\n", (long)left_ticks);
    uart_print(buf);
  }
  else
  {
    snprintf(buf, sizeof(buf), "  [FAIL] Only %ld ticks detected!\r\n", (long)left_ticks);
    uart_print("         Check TB6612 AIN1/AIN2/AO1/AO2 or Encoder C1/C2 (PB4/PB5).\r\n");
  }

  /* -----------------------------------------------------------------
   * STEP 3: Right Motor (Channel B) & Right Encoder (TIM4)
   * ----------------------------------------------------------------- */
  uart_print("-----------------------------------------------------\r\n");
  uart_print("[TEST 3/4] Right Motor (Channel B) & Encoder (TIM4)\r\n");
  uart_print("  -> Spinning Right Motor forward at PWM 500 for 1.2s...\r\n");

  encoder_reset();
  motor_set_speeds(0, 500);
  HAL_Delay(1200);
  motor_set_speeds(0, 0);
  HAL_Delay(200);

  encoder_update(1400);
  const encoder_data_t *enc_right = encoder_get_data();
  int32_t right_ticks = enc_right->total_ticks_r;

  if (right_ticks > 15)
  {
    snprintf(buf, sizeof(buf), "  [PASS] Right Motor & Encoder OK! (+%ld ticks detected)\r\n", (long)right_ticks);
    uart_print(buf);
  }
  else if (right_ticks < -15)
  {
    snprintf(buf, sizeof(buf), "  [WARN] Right Motor reversed (%ld ticks). Swap BO1/BO2 if needed.\r\n", (long)right_ticks);
    uart_print(buf);
  }
  else
  {
    snprintf(buf, sizeof(buf), "  [FAIL] Only %ld ticks detected!\r\n", (long)right_ticks);
    uart_print("         Check TB6612 BIN1/BIN2/BO1/BO2 or Encoder C1/C2 (PB6/PB7).\r\n");
  }

  /* -----------------------------------------------------------------
   * STEP 4: Coordinated Differential Drive Check
   * ----------------------------------------------------------------- */
  uart_print("-----------------------------------------------------\r\n");
  uart_print("[TEST 4/4] Coordinated Drive & Brake Check\r\n");
  uart_print("  -> Both Motors FORWARD at PWM 450 (0.8s)...\r\n");
  motor_set_speeds(450, 450);
  HAL_Delay(800);

  uart_print("  -> Both Motors REVERSE at PWM -450 (0.8s)...\r\n");
  motor_set_speeds(-450, -450);
  HAL_Delay(800);

  uart_print("  -> Short Brake...\r\n");
  motor_brake();
  HAL_Delay(400);
  motor_coast();

  encoder_reset();

  uart_print("=====================================================\r\n");
  uart_print("           SELF-TEST COMPLETE: SYSTEM READY!         \r\n");
  uart_print("  Streaming live #TLM telemetry to ESP32-S3 Cockpit. \r\n");
  uart_print("  (Tip: Press Nucleo Blue Button B1 to re-run test)  \r\n");
  uart_print("=====================================================\r\n\r\n");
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
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
  MX_TIM3_Init();
  MX_TIM4_Init();

  /* Initialize Subsystems */
  ring_buffer_init(&g_uart_rx_rb);
  protocol_init(&g_robot_cmd);

  /* Initialize TB6612FNG motor driver on TIM1 (PWMA PA8, PWMB PA9) */
  motor_init(&htim1);

  /* Initialize GA12-N20 Quadrature Encoders (TIM3 Left, TIM4 Right) */
  encoder_init(&htim3, &htim4);

  /* Initialize HC-SR04 Ultrasonic Distance Sensor */
  ultrasonic_init();

  /* Initialize Multi-Tier Safety Arbitrator (State Machine, Local Limits & Dead-Man) */
  safety_arbitrator_init(NULL);

  /* Start Dual-UART Non-Blocking Interrupt Reception (USART2 D0 + USART6 D9) */
  HAL_UART_Receive_IT(&huart2, &g_uart_rx_byte, 1);
  HAL_UART_Receive_IT(&huart6, &g_uart6_rx_byte, 1);

  /* Quick Power-On Audible Confirmation: Gentle 150ms motor pulse so user knows motors & power are alive */
  motor_set_speeds(450, 450);
  HAL_Delay(150);
  motor_brake();
  HAL_Delay(50);

  uart_print("\r\n=======================================================\r\n");
  uart_print("   [SYSTEM] STM32F401RE ROBOT TELEOPERATION ENGINE READY \r\n");
  uart_print("   Listening for $,x_err,gesture,conf on USART2 115200\r\n");
  uart_print("=======================================================\r\n");

  /* Loop scheduling timers */
  uint32_t last_tick_motor_10ms = HAL_GetTick();
  uint32_t last_tick_encoder_20ms = HAL_GetTick();
  uint32_t last_tick_sonar_50ms = HAL_GetTick();
  uint32_t last_tick_telemetry_200ms = HAL_GetTick();

  /* Integrated Live Control Mode by default:
   * Robot is standing by for live teleoperation commands from Laptop or ESP32!
   * (Blue Button B1 is always available to trigger the hardware self-test diagnostic) */
  bool bench_test_active = false;
  uint32_t bench_test_step_start = HAL_GetTick();
  uint8_t bench_test_phase = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* =========================================================================
     * TASK 0: Toggle Diagnostic Mode via Blue Button B1 (PC13)
     * ========================================================================= */
    if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET)
    {
      HAL_Delay(50); /* Debounce */
      if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET)
      {
        motor_brake();
        uart_print("\r\n[DIAGNOSTICS] Blue Button B1 Pressed! Running Hardware Self-Test...\r\n");
        run_hardware_selftest();
        uart_print("[DIAGNOSTICS] Self-Test Completed. Ready for live commands.\r\n");
        while (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET)
        {
          HAL_Delay(10);
        }
      }
    }

    /* =========================================================================
     * TASK 1: UART RX Auto-Recovery Watchdog (Immune to Overrun / Line Glitches)
     * ========================================================================= */
    if (huart2.RxState == HAL_UART_STATE_READY)
    {
      __HAL_UART_CLEAR_OREFLAG(&huart2);
      __HAL_UART_CLEAR_FEFLAG(&huart2);
      __HAL_UART_CLEAR_NEFLAG(&huart2);
      __HAL_UART_CLEAR_PEFLAG(&huart2);
      HAL_UART_Receive_IT(&huart2, &g_uart_rx_byte, 1);
    }
    if (huart6.RxState == HAL_UART_STATE_READY)
    {
      __HAL_UART_CLEAR_OREFLAG(&huart6);
      __HAL_UART_CLEAR_FEFLAG(&huart6);
      __HAL_UART_CLEAR_NEFLAG(&huart6);
      __HAL_UART_CLEAR_PEFLAG(&huart6);
      HAL_UART_Receive_IT(&huart6, &g_uart6_rx_byte, 1);
    }

    /* Process incoming stream from ring buffer */
    if (protocol_process_stream(&g_uart_rx_rb, &g_robot_cmd))
    {
      /* Flash green LED on every valid packet received */
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

      if (bench_test_active)
      {
        bench_test_active = false;
        uart_print("[AUTO] Command received! Switched to live control.\r\n");
      }
    }

    /* Ultrasonic distance acquisition (Every 50 ms) */
    if ((now - last_tick_sonar_50ms) >= 50U)
    {
      last_tick_sonar_50ms = now;
      ultrasonic_read_distance_cm();
    }

    /* =========================================================================
     * TASK 2: Continuous Bench-Test Engine (When in Diagnostic Mode)
     * ========================================================================= */
    if (bench_test_active)
    {
      uint32_t phase_elapsed = now - bench_test_step_start;

      switch (bench_test_phase)
      {
        case 0: /* Phase 0: Left Motor Forward (1.0 sec) */
          motor_set_speeds(550, 0);
          HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
          if (phase_elapsed >= 1000U)
          {
            motor_set_speeds(0, 0);
            bench_test_phase = 1;
            bench_test_step_start = now;
            char msg[80];
            snprintf(msg, sizeof(msg), "[CYCLE 1/3] Left Motor Ran | Enc: %ld ticks\r\n", (long)encoder_get_data()->total_ticks_l);
            uart_print(msg);
          }
          break;

        case 1: /* Pause (0.5 sec) */
          motor_set_speeds(0, 0);
          HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
          if (phase_elapsed >= 500U)
          {
            bench_test_phase = 2;
            bench_test_step_start = now;
          }
          break;

        case 2: /* Phase 2: Right Motor Forward (1.0 sec) */
          motor_set_speeds(0, 550);
          HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
          if (phase_elapsed >= 1000U)
          {
            motor_set_speeds(0, 0);
            bench_test_phase = 3;
            bench_test_step_start = now;
            char msg[80];
            snprintf(msg, sizeof(msg), "[CYCLE 2/3] Right Motor Ran | Enc: %ld ticks\r\n", (long)encoder_get_data()->total_ticks_r);
            uart_print(msg);
          }
          break;

        case 3: /* Pause (0.5 sec) */
          motor_set_speeds(0, 0);
          HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
          if (phase_elapsed >= 500U)
          {
            bench_test_phase = 4;
            bench_test_step_start = now;
          }
          break;

        case 4: /* Phase 4: Both Motors Forward (1.0 sec) */
          motor_set_speeds(500, 500);
          HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
          if (phase_elapsed >= 1000U)
          {
            motor_set_speeds(0, 0);
            bench_test_phase = 5;
            bench_test_step_start = now;
            uart_print("[CYCLE 3/3] Both Motors Ran Forward\r\n");
          }
          break;

        case 5: /* Pause before repeating (1.0 sec) */
        default:
          motor_set_speeds(0, 0);
          HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
          if (phase_elapsed >= 1000U)
          {
            bench_test_phase = 0;
            bench_test_step_start = now;
            uart_print("--- Repeating Bench-Test Cycle (Press Blue Button to Stop) ---\r\n");
          }
          break;
      }
    }
    else
    {
      /* Task 3: Multi-Tier Safety Arbitration & Local Constraints (Every 10 ms = 100 Hz) */
      if ((now - last_tick_motor_10ms) >= 10U)
      {
        last_tick_motor_10ms = now;
        safety_arbitrator_update_10ms(NULL, &g_robot_cmd, now);
      }
    }

    /* =========================================================================
     * TASK 4: Encoder Odometry & Motion Delta Tracking (Every 20 ms = 50 Hz)
     * ========================================================================= */
    if ((now - last_tick_encoder_20ms) >= 20U)
    {
      uint32_t dt_encoder = now - last_tick_encoder_20ms;
      last_tick_encoder_20ms = now;

      encoder_update(dt_encoder);
    }

    /* =========================================================================
     * TASK 5: Enriched Telemetry Feedback & Heartbeat LED (Every 50 ms = 20 Hz)
     * ========================================================================= */
    if ((now - last_tick_telemetry_200ms) >= 50U)
    {
      last_tick_telemetry_200ms = now;

      /* Heartbeat indicator */
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

      /* Telemetry packet transmission */
      const encoder_data_t *enc = encoder_get_data();
      const safety_arbitrator_t *arb = safety_arbitrator_get_instance();
      int16_t cur_pwm_l = arb->applied_pwm_left;
      int16_t cur_pwm_r = arb->applied_pwm_right;

      float cur_dist = arb->filtered_sonar_dist_cm;
      if (cur_dist < 0.0f) cur_dist = 0.0f;
      int32_t dist_whole = (int32_t)cur_dist;
      int32_t dist_tenths = (int32_t)((cur_dist - (float)dist_whole) * 10.0f);

      /* Structured Enriched Telemetry Format:
       * #TLM,enc_l,enc_r,dist_cm,pwm_l,pwm_r,state,override,last_seq,liveness_ms\r\n
       */
      char tele_buf[128];
      int len = snprintf(tele_buf, sizeof(tele_buf),
                         "#TLM,%ld,%ld,%ld.%01ld,%d,%d,%d,%d,%u,%lu\r\n",
                         enc->total_ticks_l,
                         enc->total_ticks_r,
                         (long)dist_whole,
                         (long)dist_tenths,
                         cur_pwm_l,
                         cur_pwm_r,
                         (int)arb->current_state,
                         arb->is_override_active ? 1 : 0,
                         (unsigned int)g_robot_cmd.last_admitted_seq,
                         (unsigned long)arb->liveness_elapsed_ms);

      if (len > 0 && len < (int)sizeof(tele_buf))
      {
        HAL_UART_Transmit(&huart2, (uint8_t *)tele_buf, (uint16_t)len, 50);
      }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 83;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function (Arduino Pin D9 / PC7)
  * Dedicated ST-Link-Free High-Reliability Receiver Port
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin | STBY_Pin | AIN1_Pin | AIN2_Pin | BIN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, BIN2_Pin | TRIG_Pin | AIN1_ALT_Pin | AIN2_ALT_Pin | BIN1_ALT_Pin | BIN2_ALT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins on GPIOA: LD2_Pin, STBY_Pin, AIN1_Pin (A0), AIN2_Pin (A1), BIN1_Pin (A2) */
  GPIO_InitStruct.Pin = LD2_Pin | STBY_Pin | AIN1_Pin | AIN2_Pin | BIN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins on GPIOB: BIN2_Pin (A3) + Morpho Alternate Pins PB12, PB13, PB14, PB15 */
  GPIO_InitStruct.Pin = BIN2_Pin | AIN1_ALT_Pin | AIN2_ALT_Pin | BIN1_ALT_Pin | BIN2_ALT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure Ultrasonic Sensor Pins: TRIG (PB8) and ECHO (PB9) */
  GPIO_InitStruct.Pin = TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(TRIG_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = ECHO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(ECHO_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM4_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    ring_buffer_put(&g_uart_rx_rb, g_uart_rx_byte);
    HAL_UART_Receive_IT(&huart2, &g_uart_rx_byte, 1);
  }
  else if (huart->Instance == USART6)
  {
    ring_buffer_put(&g_uart_rx_rb, g_uart6_rx_byte);
    HAL_UART_Receive_IT(&huart6, &g_uart6_rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    /* Clear Overrun (ORE), Noise (NE), Framing (FE), and Parity (PE) flags */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    /* Immediately restart reception */
    HAL_UART_Receive_IT(&huart2, &g_uart_rx_byte, 1);
  }
  else if (huart->Instance == USART6)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    HAL_UART_Receive_IT(&huart6, &g_uart6_rx_byte, 1);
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
