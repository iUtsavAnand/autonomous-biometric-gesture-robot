/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef* htim_encoder);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
/* TB6612FNG Motor Driver Pins */
#define PWMA_Pin               GPIO_PIN_8
#define PWMA_GPIO_Port         GPIOA
#define PWMB_Pin               GPIO_PIN_9
#define PWMB_GPIO_Port         GPIOA
#define STBY_Pin               GPIO_PIN_10
#define STBY_GPIO_Port         GPIOA

/* Direction Pins Mapped to Standard Labeled Arduino Header Pins A0, A1, A2, A3 
   AND Morpho Header Pins PB12, PB13, PB14, PB15 (Simultaneous Dual Drive) */
#define AIN1_Pin               GPIO_PIN_0     /* Nucleo Pin A0 (PA0) */
#define AIN1_GPIO_Port         GPIOA
#define AIN2_Pin               GPIO_PIN_1     /* Nucleo Pin A1 (PA1) */
#define AIN2_GPIO_Port         GPIOA
#define BIN1_Pin               GPIO_PIN_4     /* Nucleo Pin A2 (PA4) */
#define BIN1_GPIO_Port         GPIOA
#define BIN2_Pin               GPIO_PIN_0     /* Nucleo Pin A3 (PB0) */
#define BIN2_GPIO_Port         GPIOB

#define AIN1_ALT_Pin           GPIO_PIN_12    /* Morpho CN10 pin 16 (PB12) */
#define AIN1_ALT_GPIO_Port     GPIOB
#define AIN2_ALT_Pin           GPIO_PIN_13    /* Morpho CN10 pin 18 (PB13) */
#define AIN2_ALT_GPIO_Port     GPIOB
#define BIN1_ALT_Pin           GPIO_PIN_14    /* Morpho CN10 pin 28 (PB14) */
#define BIN1_ALT_GPIO_Port     GPIOB
#define BIN2_ALT_Pin           GPIO_PIN_15    /* Morpho CN10 pin 26 (PB15) */
#define BIN2_ALT_GPIO_Port     GPIOB

/* GA12-N20 Quadrature Encoders (TIM3 & TIM4) */
#define ENC_L_A_Pin            GPIO_PIN_4
#define ENC_L_A_GPIO_Port      GPIOB
#define ENC_L_B_Pin            GPIO_PIN_5
#define ENC_L_B_GPIO_Port      GPIOB

#define ENC_R_A_Pin            GPIO_PIN_6
#define ENC_R_A_GPIO_Port      GPIOB
#define ENC_R_B_Pin            GPIO_PIN_7
#define ENC_R_B_GPIO_Port      GPIOB

/* HC-SR04 Ultrasonic Distance Sensor */
#define TRIG_Pin               GPIO_PIN_8
#define TRIG_GPIO_Port         GPIOB
#define ECHO_Pin               GPIO_PIN_9
#define ECHO_GPIO_Port         GPIOB
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
