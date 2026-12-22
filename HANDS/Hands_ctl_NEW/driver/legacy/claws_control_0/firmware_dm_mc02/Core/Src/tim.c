#include "tim.h"

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *timer);

static void configure_pwm_timer(TIM_HandleTypeDef *timer)
{
  TIM_MasterConfigTypeDef master = {0};
  timer->Init.Prescaler = 0;
  timer->Init.CounterMode = TIM_COUNTERMODE_UP;
  timer->Init.Period = 23999U;
  timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(timer) != HAL_OK)
  {
    Error_Handler();
  }
  master.MasterOutputTrigger = TIM_TRGO_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(timer, &master) != HAL_OK)
  {
    Error_Handler();
  }
}

static void configure_pwm_channel(TIM_HandleTypeDef *timer, uint32_t channel)
{
  TIM_OC_InitTypeDef output = {0};
  output.OCMode = TIM_OCMODE_PWM1;
  output.Pulse = 0U;
  output.OCPolarity = TIM_OCPOLARITY_HIGH;
  output.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(timer, &output, channel) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_TIM1_Init(void)
{
  htim1.Instance = TIM1;
  configure_pwm_timer(&htim1);
  configure_pwm_channel(&htim1, TIM_CHANNEL_1);
  HAL_TIM_MspPostInit(&htim1);
}

void MX_TIM2_Init(void)
{
  htim2.Instance = TIM2;
  configure_pwm_timer(&htim2);
  configure_pwm_channel(&htim2, TIM_CHANNEL_1);
  configure_pwm_channel(&htim2, TIM_CHANNEL_3);
  HAL_TIM_MspPostInit(&htim2);
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer)
{
  if (timer->Instance == TIM1)
  {
    __HAL_RCC_TIM1_CLK_ENABLE();
  }
  else if (timer->Instance == TIM2)
  {
    __HAL_RCC_TIM2_CLK_ENABLE();
  }
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *timer)
{
  GPIO_InitTypeDef gpio = {0};

  if (timer->Instance == TIM1)
  {
    __HAL_RCC_GPIOE_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &gpio);
  }
  else if (timer->Instance == TIM2)
  {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &gpio);
  }
}
