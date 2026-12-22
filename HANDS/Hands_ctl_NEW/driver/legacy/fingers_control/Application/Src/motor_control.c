#include "motor_control.h"

#include <stdbool.h>
#include <stddef.h>

#include "main.h"
#include "motor_config.h"
#include "tim.h"

static const uint8_t hall_sequence[6] =
{
  MOTOR_HALL_SEQUENCE_0,
  MOTOR_HALL_SEQUENCE_1,
  MOTOR_HALL_SEQUENCE_2,
  MOTOR_HALL_SEQUENCE_3,
  MOTOR_HALL_SEQUENCE_4,
  MOTOR_HALL_SEQUENCE_5
};

static volatile MotorStatusTypeDef motor_status;
static volatile int8_t previous_sector = -1;
static volatile int8_t raw_step_for_positive;
static volatile uint32_t move_start_tick;
static volatile uint32_t stop_start_tick;
static volatile uint32_t last_hall_tick;
static volatile uint32_t speed_sample_tick;
static volatile int32_t speed_sample_counts;
static volatile uint32_t diagnostic_sample_tick;
static volatile uint32_t diagnostic_sample_fg_rising;
static volatile uint32_t diagnostic_sample_fg_total;
static volatile bool startup_boost_active;
static volatile uint32_t startup_boost_tick;
static volatile uint16_t startup_post_duty;

static uint32_t irq_lock(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void irq_unlock(uint32_t primask)
{
  if (primask == 0U)
  {
    __enable_irq();
  }
}

static bool state_is_running(MotorStateTypeDef state)
{
  return (state == MOTOR_STATE_CONTINUOUS) ||
         (state == MOTOR_STATE_DUTY_CALIBRATION) ||
         (state == MOTOR_STATE_MOVING);
}

static uint8_t read_hall_code(void)
{
  uint8_t code = 0U;

  if (HAL_GPIO_ReadPin(MOTOR_HALL1_GPIO_Port, MOTOR_HALL1_Pin) == GPIO_PIN_SET)
  {
    code |= 0x1U;
  }
  if (HAL_GPIO_ReadPin(MOTOR_HALL2_GPIO_Port, MOTOR_HALL2_Pin) == GPIO_PIN_SET)
  {
    code |= 0x2U;
  }
  if (HAL_GPIO_ReadPin(MOTOR_HALL3_GPIO_Port, MOTOR_HALL3_Pin) == GPIO_PIN_SET)
  {
    code |= 0x4U;
  }

  return code;
}

static uint8_t read_fg_level(void)
{
  return (HAL_GPIO_ReadPin(MOTOR_DRIVER_FG_GPIO_Port, MOTOR_DRIVER_FG_Pin) == GPIO_PIN_SET)
           ? 1U : 0U;
}

static int8_t hall_to_sector(uint8_t hall_code)
{
  uint8_t index;

  for (index = 0U; index < 6U; ++index)
  {
    if (hall_sequence[index] == hall_code)
    {
      return (int8_t)index;
    }
  }

  return -1;
}

static uint16_t clamp_duty(uint32_t duty_permille)
{
  if (duty_permille > MOTOR_PWM_SAFE_MAX_PERMILLE)
  {
    duty_permille = MOTOR_PWM_SAFE_MAX_PERMILLE;
  }
  return (uint16_t)duty_permille;
}

static void set_pwm_duty(uint16_t duty_permille)
{
  uint32_t compare;

  duty_permille = clamp_duty(duty_permille);
  compare = ((uint32_t)duty_permille * MOTOR_PWM_PERIOD_TICKS) / 1000U;
  if (compare >= MOTOR_PWM_PERIOD_TICKS)
  {
    compare = MOTOR_PWM_PERIOD_TICKS - 1U;
  }
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, compare);
  motor_status.duty_permille = duty_permille;
}

static void start_pwm_with_boost(uint16_t post_start_duty)
{
  startup_post_duty = clamp_duty(post_start_duty);
  startup_boost_tick = HAL_GetTick();
  startup_boost_active = (startup_post_duty < MOTOR_START_BOOST_PERMILLE);
  set_pwm_duty(startup_boost_active ? MOTOR_START_BOOST_PERMILLE : startup_post_duty);
}

static void set_brake(bool enabled)
{
  if (MOTOR_ACTIVE_BRAKE_ENABLED == 0U)
  {
    enabled = false;
  }
  /* Open-drain RESET pulls the active-low input down; SET releases it. */
  HAL_GPIO_WritePin(MOTOR_DRIVER_BRAKE_GPIO_Port, MOTOR_DRIVER_BRAKE_Pin,
                    enabled ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void set_direction(int8_t direction)
{
  bool pull_dir_low;

  if (direction >= 0)
  {
    pull_dir_low = (MOTOR_POSITIVE_DIRECTION_PULLS_DIR_LOW != 0U);
  }
  else
  {
    pull_dir_low = (MOTOR_POSITIVE_DIRECTION_PULLS_DIR_LOW == 0U);
  }

  /* Open-drain RESET pulls DIR low; SET releases it to the driver's pull-up. */
  HAL_GPIO_WritePin(MOTOR_DRIVER_DIR_GPIO_Port, MOTOR_DRIVER_DIR_Pin,
                    pull_dir_low ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void latch_fault(MotorFaultTypeDef fault)
{
  startup_boost_active = false;
  set_pwm_duty(0U);
  set_brake(true);
  motor_status.state = MOTOR_STATE_FAULT;
  motor_status.fault = fault;
  motor_status.direction = 0;
  motor_status.target_output_rpm = 0U;
}

static int32_t rounded_divide_s64(int64_t numerator, int64_t denominator)
{
  if (numerator >= 0)
  {
    numerator += denominator / 2;
  }
  else
  {
    numerator -= denominator / 2;
  }
  return (int32_t)(numerator / denominator);
}

static uint16_t initial_duty_for_output_rpm(uint16_t output_rpm)
{
  uint32_t duty = ((uint32_t)output_rpm * 100000U
                  + (MOTOR_NO_LOAD_OUTPUT_RPM_X100 / 2U))
                / MOTOR_NO_LOAD_OUTPUT_RPM_X100;

  if (duty < MOTOR_PWM_MIN_RUN_PERMILLE)
  {
    duty = MOTOR_PWM_MIN_RUN_PERMILLE;
  }
  return clamp_duty(duty);
}

static uint16_t calculate_output_rpm(int32_t delta_counts, uint32_t elapsed_ms)
{
  uint64_t numerator;
  uint64_t denominator;

  if ((delta_counts == 0) || (elapsed_ms == 0U))
  {
    return 0U;
  }
  if (delta_counts < 0)
  {
    delta_counts = -delta_counts;
  }

  numerator = (uint64_t)(uint32_t)delta_counts * 60000000ULL;
  denominator = (uint64_t)elapsed_ms * 6ULL * (uint64_t)MOTOR_POLE_PAIRS
              * (uint64_t)MOTOR_GEAR_RATIO_X1000;
  numerator += denominator / 2ULL;
  numerator /= denominator;
  return (numerator > UINT16_MAX) ? UINT16_MAX : (uint16_t)numerator;
}

int32_t Motor_AngleMilliDegToCounts(int32_t angle_mdeg)
{
  int64_t numerator = (int64_t)angle_mdeg * 6LL * (int64_t)MOTOR_POLE_PAIRS
                    * (int64_t)MOTOR_GEAR_RATIO_X1000;
  return rounded_divide_s64(numerator, 360000000LL);
}

int32_t Motor_CountsToAngleMilliDeg(int32_t counts)
{
  int64_t denominator = 6LL * (int64_t)MOTOR_POLE_PAIRS
                      * (int64_t)MOTOR_GEAR_RATIO_X1000;
  return rounded_divide_s64((int64_t)counts * 360000000LL, denominator);
}

uint16_t Motor_DutyPermilleToEstimatedOutputRpm(uint16_t duty_permille)
{
  uint32_t rpm;

  if (duty_permille > 1000U)
  {
    duty_permille = 1000U;
  }
  rpm = ((uint32_t)duty_permille * MOTOR_NO_LOAD_OUTPUT_RPM_X100 + 50000U) / 100000U;
  return (uint16_t)rpm;
}

uint16_t Motor_OutputRpmToEstimatedMotorRpm(uint16_t output_rpm)
{
  uint32_t motor_rpm = ((uint32_t)output_rpm * MOTOR_GEAR_RATIO_X1000 + 500U) / 1000U;
  return (motor_rpm > UINT16_MAX) ? UINT16_MAX : (uint16_t)motor_rpm;
}

void Motor_ControlInit(void)
{
  uint32_t now;

  set_pwm_duty(0U);
  set_brake(false);
  set_direction(1);

  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  now = HAL_GetTick();
  motor_status.state = MOTOR_STATE_IDLE;
  motor_status.fault = MOTOR_FAULT_NONE;
  motor_status.position_counts = 0;
  motor_status.target_counts = 0;
  motor_status.hall_code = read_hall_code();
  motor_status.direction = 0;
  motor_status.duty_permille = 0U;
  motor_status.target_output_rpm = 0U;
  motor_status.measured_output_rpm = 0U;
  motor_status.last_move_elapsed_ms = 0U;
  motor_status.fg_level = read_fg_level();
  motor_status.fg_rising_edges = 0U;
  motor_status.fg_falling_edges = 0U;
  motor_status.fg_rising_hz = 0U;
  motor_status.fg_total_edge_hz = 0U;
  motor_status.hall_irq_edges = 0U;
  motor_status.hall_valid_edges = 0U;
  motor_status.hall_invalid_edges = 0U;
  previous_sector = hall_to_sector(motor_status.hall_code);
  raw_step_for_positive = 0;
  move_start_tick = now;
  stop_start_tick = now;
  last_hall_tick = now;
  speed_sample_tick = now;
  speed_sample_counts = 0;
  diagnostic_sample_tick = now;
  diagnostic_sample_fg_rising = 0U;
  diagnostic_sample_fg_total = 0U;
  startup_boost_active = false;
  startup_boost_tick = now;
  startup_post_duty = 0U;
}

static MotorResultTypeDef prepare_start(int8_t direction)
{
  uint8_t hall_code;
  int8_t sector;

  if (motor_status.state == MOTOR_STATE_FAULT)
  {
    return MOTOR_RESULT_FAULT;
  }
  if (state_is_running(motor_status.state) || (motor_status.state == MOTOR_STATE_STOPPING))
  {
    return MOTOR_RESULT_BUSY;
  }

  hall_code = read_hall_code();
  sector = hall_to_sector(hall_code);
  motor_status.hall_code = hall_code;
  if (sector < 0)
  {
    latch_fault(MOTOR_FAULT_INVALID_HALL);
    return MOTOR_RESULT_FAULT;
  }

  previous_sector = sector;
  motor_status.direction = direction;
  motor_status.fault = MOTOR_FAULT_NONE;
  last_hall_tick = HAL_GetTick();
  move_start_tick = last_hall_tick;
  speed_sample_tick = last_hall_tick;
  speed_sample_counts = motor_status.position_counts;
  motor_status.measured_output_rpm = 0U;
  set_direction(direction);
  set_brake(false);
  return MOTOR_RESULT_OK;
}

static MotorResultTypeDef start_move_to_counts(int32_t target_counts)
{
  int32_t error;
  MotorResultTypeDef result;
  uint32_t primask;

  primask = irq_lock();
  error = target_counts - motor_status.position_counts;
  if (error == 0)
  {
    motor_status.target_counts = target_counts;
    motor_status.state = MOTOR_STATE_TARGET_REACHED;
    irq_unlock(primask);
    return MOTOR_RESULT_TOO_SMALL;
  }

  result = prepare_start((error > 0) ? 1 : -1);
  if (result != MOTOR_RESULT_OK)
  {
    irq_unlock(primask);
    return result;
  }

  motor_status.target_counts = target_counts;
  motor_status.target_output_rpm = MOTOR_ANGLE_TARGET_OUTPUT_RPM;
  motor_status.last_move_elapsed_ms = 0U;
  motor_status.state = MOTOR_STATE_MOVING;
  start_pwm_with_boost(initial_duty_for_output_rpm(MOTOR_ANGLE_TARGET_OUTPUT_RPM));
  irq_unlock(primask);
  return MOTOR_RESULT_OK;
}

MotorResultTypeDef Motor_MoveRelativeMilliDeg(int32_t angle_mdeg)
{
  int32_t delta_counts = Motor_AngleMilliDegToCounts(angle_mdeg);
  int32_t current_counts;
  int64_t target_counts;
  uint32_t primask;

  if ((angle_mdeg > MOTOR_MAX_LOGICAL_TRAVEL_MDEG) ||
      (angle_mdeg < -MOTOR_MAX_LOGICAL_TRAVEL_MDEG))
  {
    return MOTOR_RESULT_RANGE;
  }
  if (delta_counts == 0)
  {
    return MOTOR_RESULT_TOO_SMALL;
  }

  primask = irq_lock();
  current_counts = motor_status.position_counts;
  irq_unlock(primask);
  target_counts = (int64_t)current_counts + (int64_t)delta_counts;
  if ((target_counts > INT32_MAX) || (target_counts < INT32_MIN))
  {
    return MOTOR_RESULT_RANGE;
  }
  return start_move_to_counts((int32_t)target_counts);
}

MotorResultTypeDef Motor_MoveToMilliDeg(int32_t angle_mdeg)
{
  if ((angle_mdeg > MOTOR_MAX_LOGICAL_TRAVEL_MDEG) ||
      (angle_mdeg < -MOTOR_MAX_LOGICAL_TRAVEL_MDEG))
  {
    return MOTOR_RESULT_RANGE;
  }
  return start_move_to_counts(Motor_AngleMilliDegToCounts(angle_mdeg));
}

MotorResultTypeDef Motor_StartContinuousRpm(int16_t output_rpm)
{
  MotorResultTypeDef result;
  uint32_t primask;
  int32_t signed_rpm = output_rpm;
  uint16_t rpm_magnitude = (uint16_t)((signed_rpm < 0) ? -signed_rpm : signed_rpm);
  int8_t direction = (signed_rpm < 0) ? -1 : 1;

  if ((rpm_magnitude < MOTOR_CONTINUOUS_RPM_MIN) ||
      (rpm_magnitude > MOTOR_CONTINUOUS_RPM_MAX))
  {
    return MOTOR_RESULT_INVALID_ARGUMENT;
  }

  primask = irq_lock();
  result = prepare_start(direction);
  if (result == MOTOR_RESULT_OK)
  {
    motor_status.target_counts = motor_status.position_counts;
    motor_status.target_output_rpm = output_rpm;
    motor_status.state = MOTOR_STATE_CONTINUOUS;
    start_pwm_with_boost(initial_duty_for_output_rpm(rpm_magnitude));
  }
  irq_unlock(primask);
  return result;
}

MotorResultTypeDef Motor_SetContinuousRpm(int16_t output_rpm)
{
  uint32_t primask;
  int32_t signed_rpm = output_rpm;
  uint16_t rpm_magnitude = (uint16_t)((signed_rpm < 0) ? -signed_rpm : signed_rpm);
  int8_t direction = (signed_rpm < 0) ? -1 : 1;

  if ((rpm_magnitude < MOTOR_CONTINUOUS_RPM_MIN) ||
      (rpm_magnitude > MOTOR_CONTINUOUS_RPM_MAX))
  {
    return MOTOR_RESULT_INVALID_ARGUMENT;
  }

  primask = irq_lock();
  if (motor_status.state == MOTOR_STATE_CONTINUOUS)
  {
    if (motor_status.direction != direction)
    {
      irq_unlock(primask);
      return MOTOR_RESULT_BUSY;
    }
    motor_status.target_output_rpm = output_rpm;
    /* Rebase PWM immediately when the requested speed changes. Without this,
       a large step such as 10 -> 7 rpm can take many seconds because the
       feedback trim intentionally changes duty only in small increments. */
    startup_boost_active = false;
    startup_post_duty = initial_duty_for_output_rpm(rpm_magnitude);
    set_pwm_duty(startup_post_duty);
    speed_sample_tick = HAL_GetTick();
    speed_sample_counts = motor_status.position_counts;
    motor_status.measured_output_rpm = 0U;
    irq_unlock(primask);
    return MOTOR_RESULT_OK;
  }
  irq_unlock(primask);
  return Motor_StartContinuousRpm(output_rpm);
}

MotorResultTypeDef Motor_SetCalibrationDuty(uint16_t duty_permille)
{
  MotorResultTypeDef result;
  uint32_t primask;

  if ((duty_permille < MOTOR_CAL_DUTY_MIN_PERMILLE) ||
      (duty_permille > MOTOR_CAL_DUTY_MAX_PERMILLE))
  {
    return MOTOR_RESULT_INVALID_ARGUMENT;
  }

  primask = irq_lock();
  if (motor_status.state == MOTOR_STATE_DUTY_CALIBRATION)
  {
    /* A subsequent u command changes the fixed duty immediately. This is
       useful for stepping downward while the module is already rotating. */
    startup_boost_active = false;
    startup_post_duty = duty_permille;
    set_pwm_duty(duty_permille);
    irq_unlock(primask);
    return MOTOR_RESULT_OK;
  }

  result = prepare_start(1);
  if (result == MOTOR_RESULT_OK)
  {
    motor_status.target_counts = motor_status.position_counts;
    motor_status.target_output_rpm = 0U;
    motor_status.state = MOTOR_STATE_DUTY_CALIBRATION;
    start_pwm_with_boost(duty_permille);
  }
  irq_unlock(primask);
  return result;
}

void Motor_Stop(void)
{
  uint32_t primask = irq_lock();

  startup_boost_active = false;
  set_pwm_duty(0U);
  set_brake(false);
  if (motor_status.state != MOTOR_STATE_FAULT)
  {
    motor_status.state = MOTOR_STATE_STOPPING;
    motor_status.target_counts = motor_status.position_counts;
    stop_start_tick = HAL_GetTick();
  }
  motor_status.direction = 0;
  motor_status.target_output_rpm = 0U;
  irq_unlock(primask);
}

MotorResultTypeDef Motor_ClearFault(void)
{
  int8_t sector;
  uint32_t primask = irq_lock();

  set_pwm_duty(0U);
  startup_boost_active = false;
  set_brake(true);
  motor_status.hall_code = read_hall_code();
  sector = hall_to_sector(motor_status.hall_code);
  if (sector < 0)
  {
    motor_status.fault = MOTOR_FAULT_INVALID_HALL;
    motor_status.state = MOTOR_STATE_FAULT;
    irq_unlock(primask);
    return MOTOR_RESULT_FAULT;
  }

  previous_sector = sector;
  motor_status.fault = MOTOR_FAULT_NONE;
  motor_status.state = MOTOR_STATE_IDLE;
  motor_status.target_counts = motor_status.position_counts;
  motor_status.direction = 0;
  motor_status.target_output_rpm = 0U;
  motor_status.measured_output_rpm = 0U;
  last_hall_tick = HAL_GetTick();
  speed_sample_tick = last_hall_tick;
  speed_sample_counts = motor_status.position_counts;
  irq_unlock(primask);
  return MOTOR_RESULT_OK;
}

void Motor_SetLogicalZero(void)
{
  uint32_t primask = irq_lock();

  set_pwm_duty(0U);
  startup_boost_active = false;
  set_brake(true);
  motor_status.position_counts = 0;
  motor_status.target_counts = 0;
  motor_status.direction = 0;
  motor_status.target_output_rpm = 0U;
  motor_status.measured_output_rpm = 0U;
  if (motor_status.state != MOTOR_STATE_FAULT)
  {
    motor_status.state = MOTOR_STATE_IDLE;
  }
  speed_sample_counts = 0;
  speed_sample_tick = HAL_GetTick();
  irq_unlock(primask);
}

void Motor_GetStatus(MotorStatusTypeDef *status)
{
  uint32_t primask;

  if (status == NULL)
  {
    return;
  }

  primask = irq_lock();
  *status = motor_status;
  irq_unlock(primask);
}

void Motor_ResetDiagnostics(void)
{
  uint32_t now;
  uint32_t primask = irq_lock();

  now = HAL_GetTick();
  motor_status.fg_level = read_fg_level();
  motor_status.fg_rising_edges = 0U;
  motor_status.fg_falling_edges = 0U;
  motor_status.fg_rising_hz = 0U;
  motor_status.fg_total_edge_hz = 0U;
  motor_status.hall_irq_edges = 0U;
  motor_status.hall_valid_edges = 0U;
  motor_status.hall_invalid_edges = 0U;
  diagnostic_sample_tick = now;
  diagnostic_sample_fg_rising = 0U;
  diagnostic_sample_fg_total = 0U;
  irq_unlock(primask);
}

void Motor_FgEdgeIRQ(void)
{
  motor_status.fg_level = read_fg_level();
  if (motor_status.fg_level != 0U)
  {
    ++motor_status.fg_rising_edges;
  }
  else
  {
    ++motor_status.fg_falling_edges;
  }
}

void Motor_HallEdgeIRQ(void)
{
  uint8_t hall_code = read_hall_code();
  int8_t sector = hall_to_sector(hall_code);
  int8_t raw_step;
  int8_t logical_step;
  int32_t error;

  ++motor_status.hall_irq_edges;
  motor_status.hall_code = hall_code;
  if (sector < 0)
  {
    ++motor_status.hall_invalid_edges;
    /* A branched Hall line can briefly pass through 000/111 during an edge.
       Keep the last valid sector; the control task rejects a code that stays
       invalid longer than MOTOR_INVALID_HALL_FILTER_MS. */
    return;
  }

  if (previous_sector < 0)
  {
    previous_sector = sector;
    return;
  }
  if (sector == previous_sector)
  {
    return;
  }

  raw_step = sector - previous_sector;
  if (raw_step == -5)
  {
    raw_step = 1;
  }
  else if (raw_step == 5)
  {
    raw_step = -1;
  }
  else if ((raw_step != 1) && (raw_step != -1))
  {
    ++motor_status.hall_invalid_edges;
    if (state_is_running(motor_status.state))
    {
      latch_fault(MOTOR_FAULT_HALL_SEQUENCE);
    }
    previous_sector = sector;
    return;
  }

  previous_sector = sector;
  ++motor_status.hall_valid_edges;
  last_hall_tick = HAL_GetTick();

  if ((raw_step_for_positive == 0) && state_is_running(motor_status.state) &&
      (motor_status.direction != 0))
  {
    /* Learn which raw Hall order corresponds to the configured positive DIR level. */
    raw_step_for_positive = raw_step * motor_status.direction;
  }

  logical_step = (raw_step_for_positive == 0) ? raw_step
                                              : raw_step * raw_step_for_positive;
  motor_status.position_counts += logical_step;

  if (!state_is_running(motor_status.state))
  {
    return;
  }
  if (logical_step != motor_status.direction)
  {
    latch_fault(MOTOR_FAULT_WRONG_DIRECTION);
    return;
  }

  if (motor_status.state == MOTOR_STATE_MOVING)
  {
    error = motor_status.target_counts - motor_status.position_counts;
    if ((error == 0) || ((error > 0) != (motor_status.direction > 0)))
    {
      set_pwm_duty(0U);
      set_brake(true);
      motor_status.last_move_elapsed_ms = HAL_GetTick() - move_start_tick;
      motor_status.state = MOTOR_STATE_TARGET_REACHED;
      motor_status.direction = 0;
      motor_status.target_output_rpm = 0U;
      return;
    }
  }
}

void Motor_ControlTask(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  int32_t delta_counts;
  int32_t error;
  int32_t adjustment;
  int32_t requested_duty;
  int32_t target_rpm_magnitude;
  uint32_t fg_rising_delta;
  uint32_t fg_total;
  uint32_t fg_total_delta;
  uint32_t primask = irq_lock();

  motor_status.fg_level = read_fg_level();
  elapsed = now - diagnostic_sample_tick;
  if (elapsed >= MOTOR_DIAGNOSTIC_PERIOD_MS)
  {
    fg_total = motor_status.fg_rising_edges + motor_status.fg_falling_edges;
    fg_rising_delta = motor_status.fg_rising_edges - diagnostic_sample_fg_rising;
    fg_total_delta = fg_total - diagnostic_sample_fg_total;
    motor_status.fg_rising_hz = (fg_rising_delta * 1000U + (elapsed / 2U)) / elapsed;
    motor_status.fg_total_edge_hz = (fg_total_delta * 1000U + (elapsed / 2U)) / elapsed;
    diagnostic_sample_tick = now;
    diagnostic_sample_fg_rising = motor_status.fg_rising_edges;
    diagnostic_sample_fg_total = fg_total;
  }

  if (startup_boost_active &&
      ((now - startup_boost_tick) >= MOTOR_START_BOOST_MS))
  {
    startup_boost_active = false;
    set_pwm_duty(startup_post_duty);
    speed_sample_tick = now;
    speed_sample_counts = motor_status.position_counts;
    motor_status.measured_output_rpm = 0U;
  }

  elapsed = now - speed_sample_tick;
  if (elapsed >= MOTOR_SPEED_CONTROL_PERIOD_MS)
  {
    delta_counts = motor_status.position_counts - speed_sample_counts;
    motor_status.measured_output_rpm = calculate_output_rpm(delta_counts, elapsed);
    speed_sample_counts = motor_status.position_counts;
    speed_sample_tick = now;

    if (((motor_status.state == MOTOR_STATE_CONTINUOUS) ||
         (motor_status.state == MOTOR_STATE_MOVING)) && !startup_boost_active)
    {
      target_rpm_magnitude = motor_status.target_output_rpm;
      if (target_rpm_magnitude < 0)
      {
        target_rpm_magnitude = -target_rpm_magnitude;
      }
      error = target_rpm_magnitude - (int32_t)motor_status.measured_output_rpm;
      if ((error > (int32_t)MOTOR_SPEED_DEADBAND_RPM) ||
          (error < -(int32_t)MOTOR_SPEED_DEADBAND_RPM))
      {
        adjustment = error / MOTOR_SPEED_CONTROL_DIVISOR;
        if (adjustment == 0)
        {
          adjustment = (error > 0) ? 1 : -1;
        }
        requested_duty = (int32_t)motor_status.duty_permille + adjustment;
        if (requested_duty < (int32_t)MOTOR_PWM_MIN_RUN_PERMILLE)
        {
          requested_duty = MOTOR_PWM_MIN_RUN_PERMILLE;
        }
        set_pwm_duty(clamp_duty((uint32_t)requested_duty));
      }
    }
  }

  if (motor_status.state == MOTOR_STATE_STOPPING)
  {
    if ((now - stop_start_tick) >= MOTOR_STOP_COAST_MS)
    {
      set_brake(true);
      motor_status.state = MOTOR_STATE_IDLE;
      motor_status.measured_output_rpm = 0U;
    }
    irq_unlock(primask);
    return;
  }

  if (!state_is_running(motor_status.state))
  {
    irq_unlock(primask);
    return;
  }

  if ((hall_to_sector(motor_status.hall_code) < 0) &&
      ((now - last_hall_tick) > MOTOR_INVALID_HALL_FILTER_MS))
  {
    latch_fault(MOTOR_FAULT_INVALID_HALL);
    irq_unlock(primask);
    return;
  }

  if ((now - last_hall_tick) > MOTOR_STALL_TIMEOUT_MS)
  {
    latch_fault(MOTOR_FAULT_STALL);
    irq_unlock(primask);
    return;
  }

  if ((motor_status.state == MOTOR_STATE_MOVING) && !startup_boost_active)
  {
    if ((now - move_start_tick) > MOTOR_MOVE_TIMEOUT_MS)
    {
      motor_status.last_move_elapsed_ms = now - move_start_tick;
      latch_fault(MOTOR_FAULT_MOVE_TIMEOUT);
      irq_unlock(primask);
      return;
    }

    /* PWM is regulated by the 10 rpm (60 deg/s) Hall speed loop above. */
  }

  irq_unlock(primask);
}
