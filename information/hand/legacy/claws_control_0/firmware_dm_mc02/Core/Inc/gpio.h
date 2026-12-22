/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.h
  * @brief   This file contains all the function prototypes for
  *          the gpio.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */

/* DM-MC02 switched 5 V output: PC15 high enables the rail and its LED. */
#define BOARD_5V_EN_Pin             GPIO_PIN_15
#define BOARD_5V_EN_GPIO_Port       GPIOC

/* DM-MC02 claw wiring: three independent PWM/DIR/BRAKE outputs and Hall inputs. */
#define M1_DIR_Pin                 GPIO_PIN_14
#define M1_DIR_GPIO_Port           GPIOE
#define M1_BRAKE_Pin               GPIO_PIN_0
#define M1_BRAKE_GPIO_Port         GPIOE
#define M1_HALL1_Pin               GPIO_PIN_3
#define M1_HALL1_GPIO_Port         GPIOD
#define M1_HALL2_Pin               GPIO_PIN_4
#define M1_HALL2_GPIO_Port         GPIOE
#define M1_HALL3_Pin               GPIO_PIN_5
#define M1_HALL3_GPIO_Port         GPIOE

#define M2_DIR_Pin                 GPIO_PIN_1
#define M2_DIR_GPIO_Port           GPIOE
#define M2_BRAKE_Pin               GPIO_PIN_10
#define M2_BRAKE_GPIO_Port         GPIOC
#define M2_HALL1_Pin               GPIO_PIN_6
#define M2_HALL1_GPIO_Port         GPIOE
#define M2_HALL2_Pin               GPIO_PIN_7
#define M2_HALL2_GPIO_Port         GPIOC
#define M2_HALL3_Pin               GPIO_PIN_8
#define M2_HALL3_GPIO_Port         GPIOC

#define M3_DIR_Pin                 GPIO_PIN_11
#define M3_DIR_GPIO_Port           GPIOC
#define M3_BRAKE_Pin               GPIO_PIN_12
#define M3_BRAKE_GPIO_Port         GPIOC
#define M3_HALL1_Pin               GPIO_PIN_9
#define M3_HALL1_GPIO_Port         GPIOC
#define M3_HALL2_Pin               GPIO_PIN_10
#define M3_HALL2_GPIO_Port         GPIOB
#define M3_HALL3_Pin               GPIO_PIN_11
#define M3_HALL3_GPIO_Port         GPIOB

/* USER CODE END Private defines */

void MX_GPIO_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif
#endif /*__ GPIO_H__ */

