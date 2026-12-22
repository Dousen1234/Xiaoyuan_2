/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : ECU16024H12 Hall-sensored angle-control demo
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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdio.h>

#include "console.h"
#include "motor_config.h"
#include "motor_control.h"
#include "usb_device.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  DEMO_MODE_ANGLE = 0,
  DEMO_MODE_CONTINUOUS
} DemoModeTypeDef;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DEMO_PRESET_COUNT 3U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static const int32_t demo_angles_mdeg[DEMO_PRESET_COUNT] =
{
  MOTOR_DEMO_ANGLE_1_MDEG,
  MOTOR_DEMO_ANGLE_2_MDEG,
  MOTOR_DEMO_ANGLE_3_MDEG
};
static const uint16_t demo_speeds_rpm[DEMO_PRESET_COUNT] =
{
  MOTOR_DEMO_SPEED_1_RPM,
  MOTOR_DEMO_SPEED_2_RPM,
  MOTOR_DEMO_SPEED_3_RPM
};
static DemoModeTypeDef demo_mode = DEMO_MODE_ANGLE;
static uint8_t demo_angle_index;
static uint8_t demo_speed_index = 1U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Demo_ButtonTask(void);
static void Demo_PrintSelection(void);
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
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* STM32H723 USB transceiver requires the VDD33USB level detector before
     starting the USB device stack. Without it the host may see no device. */
  HAL_PWREx_EnableUSBVoltageDetector();
  MX_USB_DEVICE_Init();
  Motor_ControlInit();
  Console_Init();
  Demo_PrintSelection();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    Motor_ControlTask();
    Console_Process();
    Demo_ButtonTask();
    HAL_Delay(1);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static bool Demo_StateIsActive(MotorStateTypeDef state)
{
  return (state == MOTOR_STATE_CONTINUOUS) ||
         (state == MOTOR_STATE_DUTY_CALIBRATION) ||
         (state == MOTOR_STATE_MOVING);
}

static void Demo_PrintSelection(void)
{
  char text[128];

  if (demo_mode == DEMO_MODE_ANGLE)
  {
    (void)snprintf(text, sizeof(text),
                   "ui: angle mode, selected=%ld deg; long press=start/stop\r\n",
                   (long)(demo_angles_mdeg[demo_angle_index] / 1000L));
  }
  else
  {
    uint16_t output_rpm = demo_speeds_rpm[demo_speed_index];
    (void)snprintf(text, sizeof(text),
                   "ui: continuous mode, selected=%u output-rpm (~%u motor-rpm); long press=start/stop\r\n",
                   (unsigned int)output_rpm,
                   (unsigned int)Motor_OutputRpmToEstimatedMotorRpm(output_rpm));
  }
  Console_Print(text);
}

static void Demo_HandleShortPress(void)
{
  MotorStatusTypeDef status;

  Motor_GetStatus(&status);
  if (demo_mode == DEMO_MODE_ANGLE)
  {
    demo_angle_index = (uint8_t)((demo_angle_index + 1U) % DEMO_PRESET_COUNT);
  }
  else
  {
    demo_speed_index = (uint8_t)((demo_speed_index + 1U) % DEMO_PRESET_COUNT);
    if (status.state == MOTOR_STATE_CONTINUOUS)
    {
      (void)Motor_SetContinuousRpm(demo_speeds_rpm[demo_speed_index]);
    }
  }
  Demo_PrintSelection();
}

static void Demo_HandleDoubleClick(void)
{
  MotorStatusTypeDef status;

  Motor_GetStatus(&status);
  if (Demo_StateIsActive(status.state))
  {
    Motor_Stop();
    Console_Print("ui: motor stopping before mode change\r\n");
  }
  demo_mode = (demo_mode == DEMO_MODE_ANGLE) ? DEMO_MODE_CONTINUOUS
                                              : DEMO_MODE_ANGLE;
  Demo_PrintSelection();
}

static void Demo_HandleLongPress(void)
{
  MotorStatusTypeDef status;
  MotorResultTypeDef result;
  char text[80];

  Motor_GetStatus(&status);
  if (status.state == MOTOR_STATE_FAULT)
  {
    result = Motor_ClearFault();
    (void)snprintf(text, sizeof(text), "ui: clear fault result=%u\r\n", (unsigned int)result);
  }
  else if (Demo_StateIsActive(status.state))
  {
    Motor_Stop();
    (void)snprintf(text, sizeof(text), "ui: stop requested\r\n");
  }
  else if (status.state == MOTOR_STATE_STOPPING)
  {
    (void)snprintf(text, sizeof(text), "ui: wait for stop to finish\r\n");
  }
  else if (demo_mode == DEMO_MODE_ANGLE)
  {
    result = Motor_MoveRelativeMilliDeg(demo_angles_mdeg[demo_angle_index]);
    (void)snprintf(text, sizeof(text), "ui: relative move result=%u\r\n", (unsigned int)result);
  }
  else
  {
    result = Motor_StartContinuousRpm(demo_speeds_rpm[demo_speed_index]);
    (void)snprintf(text, sizeof(text), "ui: continuous start result=%u\r\n", (unsigned int)result);
  }
  Console_Print(text);
  Console_PrintStatus();
}

static void Demo_ButtonTask(void)
{
  static GPIO_PinState last_sample = GPIO_PIN_SET;
  static GPIO_PinState stable_state = GPIO_PIN_SET;
  static uint32_t last_change_tick;
  static uint32_t press_tick;
  static uint32_t first_click_tick;
  static uint8_t click_count;
  static bool long_press_handled;
  GPIO_PinState sample = HAL_GPIO_ReadPin(USER_KEY_GPIO_Port, USER_KEY_Pin);
  uint32_t now = HAL_GetTick();

  if (sample != last_sample)
  {
    last_sample = sample;
    last_change_tick = now;
  }

  if ((sample != stable_state) && ((now - last_change_tick) >= MOTOR_BUTTON_DEBOUNCE_MS))
  {
    stable_state = sample;
    /* The DM-MC02 user key is active low. */
    if (stable_state == GPIO_PIN_RESET)
    {
      press_tick = now;
      long_press_handled = false;
    }
    else if (!long_press_handled)
    {
      if ((click_count == 1U) && ((now - first_click_tick) <= MOTOR_BUTTON_DOUBLE_CLICK_MS))
      {
        click_count = 0U;
        Demo_HandleDoubleClick();
      }
      else
      {
        if (click_count == 1U)
        {
          Demo_HandleShortPress();
        }
        click_count = 1U;
        first_click_tick = now;
      }
    }
  }

  if ((stable_state == GPIO_PIN_RESET) && !long_press_handled &&
      ((now - press_tick) >= MOTOR_BUTTON_LONG_PRESS_MS))
  {
    click_count = 0U;
    long_press_handled = true;
    Demo_HandleLongPress();
  }

  if ((stable_state == GPIO_PIN_SET) && (click_count == 1U) &&
      ((now - first_click_tick) > MOTOR_BUTTON_DOUBLE_CLICK_MS))
  {
    click_count = 0U;
    Demo_HandleShortPress();
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == MOTOR_DRIVER_FG_Pin)
  {
    Motor_FgEdgeIRQ();
  }
  else if ((GPIO_Pin == MOTOR_HALL1_Pin) ||
      (GPIO_Pin == MOTOR_HALL2_Pin) ||
      (GPIO_Pin == MOTOR_HALL3_Pin))
  {
    Motor_HallEdgeIRQ();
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
