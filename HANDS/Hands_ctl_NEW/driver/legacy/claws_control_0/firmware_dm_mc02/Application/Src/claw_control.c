#include "claw_control.h"

#include <stddef.h>

#include "claw_config.h"
#include "gpio.h"
#include "main.h"
#include "tim.h"

typedef struct
{
  volatile int32_t position_counts;
  volatile int8_t previous_sector;
  volatile uint8_t hall_code;
  volatile uint8_t invalid_edges;
  volatile uint8_t wrong_direction_edges;
  volatile uint32_t last_hall_tick;
  int32_t start_counts;
  int8_t command_direction;
  uint16_t duty_permille;
} MotorRuntime;

static const uint8_t hall_sequence[6] =
{
  CLAW_HALL_SEQUENCE_0, CLAW_HALL_SEQUENCE_1, CLAW_HALL_SEQUENCE_2,
  CLAW_HALL_SEQUENCE_3, CLAW_HALL_SEQUENCE_4, CLAW_HALL_SEQUENCE_5
};

static const int8_t hall_count_sign[CLAW_MOTOR_COUNT] =
{
  CLAW_M1_HALL_COUNT_SIGN, CLAW_M2_HALL_COUNT_SIGN, CLAW_M3_HALL_COUNT_SIGN
};

static TIM_HandleTypeDef * const pwm_timer[CLAW_MOTOR_COUNT] =
{
  &htim2, &htim2, &htim1
};

static const uint32_t pwm_channel[CLAW_MOTOR_COUNT] =
{
  TIM_CHANNEL_1, TIM_CHANNEL_3, TIM_CHANNEL_1
};

static GPIO_TypeDef * const dir_port[CLAW_MOTOR_COUNT] =
{
  M1_DIR_GPIO_Port, M2_DIR_GPIO_Port, M3_DIR_GPIO_Port
};

static const uint16_t dir_pin[CLAW_MOTOR_COUNT] =
{
  M1_DIR_Pin, M2_DIR_Pin, M3_DIR_Pin
};

static GPIO_TypeDef * const brake_port[CLAW_MOTOR_COUNT] =
{
  M1_BRAKE_GPIO_Port, M2_BRAKE_GPIO_Port, M3_BRAKE_GPIO_Port
};

static const uint16_t brake_pin[CLAW_MOTOR_COUNT] =
{
  M1_BRAKE_Pin, M2_BRAKE_Pin, M3_BRAKE_Pin
};

static GPIO_TypeDef * const hall_port[CLAW_MOTOR_COUNT][3] =
{
  {M1_HALL1_GPIO_Port, M1_HALL2_GPIO_Port, M1_HALL3_GPIO_Port},
  {M2_HALL1_GPIO_Port, M2_HALL2_GPIO_Port, M2_HALL3_GPIO_Port},
  {M3_HALL1_GPIO_Port, M3_HALL2_GPIO_Port, M3_HALL3_GPIO_Port}
};

static const uint16_t hall_pin[CLAW_MOTOR_COUNT][3] =
{
  {M1_HALL1_Pin, M1_HALL2_Pin, M1_HALL3_Pin},
  {M2_HALL1_Pin, M2_HALL2_Pin, M2_HALL3_Pin},
  {M3_HALL1_Pin, M3_HALL2_Pin, M3_HALL3_Pin}
};

static volatile MotorRuntime motors[CLAW_MOTOR_COUNT];
static volatile ClawState claw_state;
static volatile uint8_t fault_mask;
static volatile uint8_t last_command_sequence;
static volatile uint8_t last_command_result;
static volatile uint32_t last_command_tick;
static volatile int32_t target_counts;
static volatile bool new_fault_pending;
static bool action_sequence_valid;
static uint8_t last_action_sequence;
static uint32_t move_start_tick;
static uint32_t motion_enable_tick;
static uint32_t startup_boost_end_tick;
static uint32_t last_control_tick;
static uint32_t sync_fault_start_tick;
static uint8_t diagnostic_counter;
static uint16_t requested_base_duty;
static uint8_t active_motor_mask;
static bool zero_calibrated;

static ClawResult record_command_result(ClawResult result)
{
  last_command_result = (uint8_t)result;
  return result;
}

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

static int32_t rounded_divide_s64(int64_t numerator, int64_t denominator)
{
  numerator += (numerator >= 0) ? (denominator / 2) : -(denominator / 2);
  return (int32_t)(numerator / denominator);
}

static int32_t abs_i32(int32_t value)
{
  return (value < 0) ? -value : value;
}

static uint8_t command_motor_mask(ClawCommandOpcode opcode)
{
  switch (opcode)
  {
    case CLAW_COMMAND_SET_TARGET:
      return (uint8_t)((1U << CLAW_MOTOR_COUNT) - 1U);
    case CLAW_COMMAND_SET_TARGET_M1:
      return 1U << 0U;
    case CLAW_COMMAND_SET_TARGET_M2:
      return 1U << 1U;
    case CLAW_COMMAND_SET_TARGET_M3:
      return 1U << 2U;
    default:
      return 0U;
  }
}

static uint8_t active_motor_count(uint8_t motor_mask)
{
  uint8_t count = 0U;
  uint8_t motor;
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    if ((motor_mask & (uint8_t)(1U << motor)) != 0U)
    {
      ++count;
    }
  }
  return count;
}

static int16_t clamp_i16(int32_t value)
{
  if (value > INT16_MAX)
  {
    return INT16_MAX;
  }
  if (value < INT16_MIN)
  {
    return INT16_MIN;
  }
  return (int16_t)value;
}

static uint8_t read_hall_code(uint8_t motor)
{
  uint8_t code = 0U;
  uint8_t phase;
  for (phase = 0U; phase < 3U; ++phase)
  {
    if (HAL_GPIO_ReadPin(hall_port[motor][phase], hall_pin[motor][phase]) == GPIO_PIN_SET)
    {
      code |= (uint8_t)(1U << phase);
    }
  }
  return code;
}

static int8_t hall_to_sector(uint8_t code)
{
  uint8_t index;
  for (index = 0U; index < 6U; ++index)
  {
    if (hall_sequence[index] == code)
    {
      return (int8_t)index;
    }
  }
  return -1;
}

static void set_pwm(uint8_t motor, uint16_t duty_permille)
{
  uint32_t compare;
  if ((claw_state == CLAW_STATE_FAULT) && (duty_permille > 0U))
  {
    duty_permille = 0U;
  }
  if (duty_permille > CLAW_PWM_SAFE_MAX_PERMILLE)
  {
    duty_permille = CLAW_PWM_SAFE_MAX_PERMILLE;
  }
  compare = ((uint32_t)duty_permille * CLAW_PWM_PERIOD_TICKS) / 1000U;
  __HAL_TIM_SET_COMPARE(pwm_timer[motor], pwm_channel[motor], compare);
  motors[motor].duty_permille = duty_permille;
}

static void set_brake(bool enabled)
{
  uint8_t motor;
  if (CLAW_ACTIVE_BRAKE_ENABLED == 0U)
  {
    enabled = false;
  }
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    HAL_GPIO_WritePin(brake_port[motor], brake_pin[motor],
                      enabled ? GPIO_PIN_RESET : GPIO_PIN_SET);
  }
}

static void set_direction(int8_t direction, uint8_t motor_mask)
{
  uint8_t motor;
  bool pull_low = (direction >= 0) ? (CLAW_POSITIVE_DIR_PULLS_LOW != 0U)
                                   : (CLAW_POSITIVE_DIR_PULLS_LOW == 0U);
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    if ((motor_mask & (uint8_t)(1U << motor)) != 0U)
    {
      HAL_GPIO_WritePin(dir_port[motor], dir_pin[motor],
                        pull_low ? GPIO_PIN_RESET : GPIO_PIN_SET);
      motors[motor].command_direction = direction;
    }
  }
}

static void stop_all(bool brake_enabled)
{
  uint8_t motor;
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    set_pwm(motor, 0U);
    motors[motor].command_direction = 0;
  }
  set_brake(brake_enabled);
}

static void latch_fault(uint8_t mask)
{
  fault_mask |= mask;
  claw_state = CLAW_STATE_FAULT;
  new_fault_pending = true;
  stop_all(true);
}

static uint16_t speed_to_duty(uint8_t speed_drpm)
{
  uint32_t duty;
  if (speed_drpm == 0U)
  {
    speed_drpm = CLAW_DEFAULT_SPEED_DRPM;
  }
  if (speed_drpm < CLAW_MIN_SPEED_DRPM)
  {
    speed_drpm = CLAW_MIN_SPEED_DRPM;
  }
  if (speed_drpm > CLAW_MAX_SPEED_DRPM)
  {
    speed_drpm = CLAW_MAX_SPEED_DRPM;
  }
  duty = ((uint32_t)speed_drpm * 10000U + 1213U) / 2427U;
  if (duty < CLAW_PWM_MIN_RUN_PERMILLE)
  {
    duty = CLAW_PWM_MIN_RUN_PERMILLE;
  }
  if (duty > CLAW_PWM_SAFE_MAX_PERMILLE)
  {
    duty = CLAW_PWM_SAFE_MAX_PERMILLE;
  }
  return (uint16_t)duty;
}

int32_t ClawControl_AngleMilliDegToCounts(int32_t angle_mdeg)
{
  int64_t numerator = (int64_t)angle_mdeg * 6LL * CLAW_MOTOR_POLE_PAIRS
                    * CLAW_TOTAL_GEAR_RATIO_X1000;
  return rounded_divide_s64(numerator, 360000000LL);
}

int32_t ClawControl_CountsToAngleMilliDeg(int32_t counts)
{
  int64_t denominator = 6LL * CLAW_MOTOR_POLE_PAIRS * CLAW_TOTAL_GEAR_RATIO_X1000;
  return rounded_divide_s64((int64_t)counts * 360000000LL, denominator);
}

void ClawControl_Init(void)
{
  uint8_t motor;
  uint32_t now = HAL_GetTick();

  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    set_pwm(motor, 0U);
    motors[motor].position_counts = 0;
    motors[motor].hall_code = read_hall_code(motor);
    motors[motor].previous_sector = hall_to_sector(motors[motor].hall_code);
    motors[motor].invalid_edges = 0U;
    motors[motor].wrong_direction_edges = 0U;
    motors[motor].last_hall_tick = now;
    motors[motor].start_counts = 0;
    motors[motor].command_direction = 0;
    motors[motor].duty_permille = 0U;
  }
  set_brake(true);
  set_direction(1, (uint8_t)((1U << CLAW_MOTOR_COUNT) - 1U));
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    motors[motor].command_direction = 0;
  }

  if ((HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK))
  {
    Error_Handler();
  }

  claw_state = CLAW_STATE_IDLE;
  fault_mask = 0U;
  last_command_sequence = 0U;
  last_command_result = (uint8_t)CLAW_RESULT_OK;
  last_command_tick = now;
  target_counts = 0;
  new_fault_pending = false;
  action_sequence_valid = false;
  move_start_tick = now;
  motion_enable_tick = now;
  startup_boost_end_tick = now;
  last_control_tick = now;
  sync_fault_start_tick = 0U;
  diagnostic_counter = 0U;
  requested_base_duty = speed_to_duty(CLAW_DEFAULT_SPEED_DRPM);
  active_motor_mask = (uint8_t)((1U << CLAW_MOTOR_COUNT) - 1U);
  zero_calibrated = false;
}

static ClawResult start_move(int32_t requested_target_counts,
                             uint8_t speed_drpm,
                             uint8_t motor_mask)
{
  uint8_t motor;
  uint8_t invalid_hall_mask = 0U;
  int64_t error_sum = 0;
  uint32_t now;
  uint16_t base_duty = speed_to_duty(speed_drpm);

  if (claw_state == CLAW_STATE_FAULT)
  {
    return CLAW_RESULT_FAULT;
  }
  if (claw_state == CLAW_STATE_MOVING)
  {
    return CLAW_RESULT_BUSY;
  }
  if (active_motor_count(motor_mask) == 0U)
  {
    return CLAW_RESULT_INVALID;
  }

  now = HAL_GetTick();
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    if ((motor_mask & (uint8_t)(1U << motor)) == 0U)
    {
      continue;
    }
    motors[motor].hall_code = read_hall_code(motor);
    motors[motor].previous_sector = hall_to_sector(motors[motor].hall_code);
    if (motors[motor].previous_sector < 0)
    {
      invalid_hall_mask |= (uint8_t)(1U << motor);
    }
  }
  if (invalid_hall_mask != 0U)
  {
    latch_fault(invalid_hall_mask);
    return CLAW_RESULT_FAULT;
  }

  requested_base_duty = base_duty;
  target_counts = requested_target_counts;
  active_motor_mask = motor_mask;
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    if ((motor_mask & (uint8_t)(1U << motor)) != 0U)
    {
      error_sum += (int64_t)target_counts - motors[motor].position_counts;
    }
    motors[motor].start_counts = motors[motor].position_counts;
    motors[motor].wrong_direction_edges = 0U;
    motors[motor].invalid_edges = 0U;
    motors[motor].last_hall_tick = now;
    set_pwm(motor, 0U);
  }
  set_brake(true);
  set_direction((error_sum >= 0) ? 1 : -1, motor_mask);
  move_start_tick = now;
  motion_enable_tick = now + CLAW_DIRECTION_SETTLE_MS;
  startup_boost_end_tick = motion_enable_tick + CLAW_START_BOOST_MS;
  sync_fault_start_tick = 0U;
  claw_state = CLAW_STATE_MOVING;
  return CLAW_RESULT_OK;
}

ClawResult ClawControl_HandleCommand(const ClawCommand *command)
{
  int32_t target_mdeg;
  uint8_t motor;
  uint8_t motor_mask;
  uint8_t selected_count;

  if (command == NULL)
  {
    return record_command_result(CLAW_RESULT_INVALID);
  }

  last_command_tick = HAL_GetTick();
  last_command_sequence = command->sequence;
  if (command->opcode == CLAW_COMMAND_HEARTBEAT)
  {
    return CLAW_RESULT_OK;
  }

  if (action_sequence_valid && (command->sequence == last_action_sequence))
  {
    return (ClawResult)last_command_result;
  }
  action_sequence_valid = true;
  last_action_sequence = command->sequence;

  switch (command->opcode)
  {
    case CLAW_COMMAND_SET_TARGET:
    case CLAW_COMMAND_SET_TARGET_M1:
    case CLAW_COMMAND_SET_TARGET_M2:
    case CLAW_COMMAND_SET_TARGET_M3:
      motor_mask = command_motor_mask(command->opcode);
      selected_count = active_motor_count(motor_mask);
      if ((command->speed_drpm != 0U) &&
          ((command->speed_drpm < CLAW_MIN_SPEED_DRPM) ||
           (command->speed_drpm > CLAW_MAX_SPEED_DRPM)))
      {
        return record_command_result(CLAW_RESULT_RANGE);
      }
      target_mdeg = (int32_t)command->target_cdeg * 10L;
      if ((command->flags & CLAW_COMMAND_FLAG_RELATIVE) != 0U)
      {
        int32_t position_sum = 0;
        for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
        {
          if ((motor_mask & (uint8_t)(1U << motor)) != 0U)
          {
            position_sum += motors[motor].position_counts;
          }
        }
        target_mdeg += ClawControl_CountsToAngleMilliDeg(
            position_sum / (int32_t)selected_count);
        /* After zeroing, relative open commands stop at the physical-zero
           coordinate. Before zeroing, allow a bounded negative commissioning
           range so the user can reach the mechanical open limit first. */
        if (target_mdeg < (zero_calibrated ?
                           CLAW_MIN_TARGET_MDEG :
                           CLAW_PREZERO_MIN_TARGET_MDEG))
        {
          target_mdeg = zero_calibrated ?
                        CLAW_MIN_TARGET_MDEG :
                        CLAW_PREZERO_MIN_TARGET_MDEG;
        }
        else if (target_mdeg > CLAW_MAX_TARGET_MDEG)
        {
          target_mdeg = CLAW_MAX_TARGET_MDEG;
        }
      }
      else if ((target_mdeg < CLAW_MIN_TARGET_MDEG) ||
               (target_mdeg > CLAW_MAX_TARGET_MDEG))
      {
        return record_command_result(CLAW_RESULT_RANGE);
      }

      /* A pure synchronization fault stops the group, but it should still
       * permit a technician to recover one selected motor with f1/f2/f3.
       * Do not bypass motor, Hall, communication, or mixed faults.  The
       * selected motor is revalidated by start_move() below. */
      if (claw_state == CLAW_STATE_FAULT)
      {
        if ((fault_mask != CLAW_FAULT_SYNC) || (selected_count != 1U))
        {
          return record_command_result(CLAW_RESULT_FAULT);
        }
        fault_mask = 0U;
        new_fault_pending = false;
        sync_fault_start_tick = 0U;
        claw_state = CLAW_STATE_IDLE;
      }
      return record_command_result(
          start_move(ClawControl_AngleMilliDegToCounts(target_mdeg),
                     command->speed_drpm, motor_mask));

    case CLAW_COMMAND_STOP:
      stop_all(true);
      claw_state = (fault_mask == 0U) ? CLAW_STATE_IDLE : CLAW_STATE_FAULT;
      return record_command_result(CLAW_RESULT_OK);

    case CLAW_COMMAND_CLEAR_FAULT:
      stop_all(true);
      for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
      {
        motors[motor].invalid_edges = 0U;
        motors[motor].wrong_direction_edges = 0U;
        motors[motor].hall_code = read_hall_code(motor);
        motors[motor].previous_sector = hall_to_sector(motors[motor].hall_code);
        if (motors[motor].previous_sector < 0)
        {
          return record_command_result(CLAW_RESULT_FAULT);
        }
      }
      fault_mask = 0U;
      new_fault_pending = false;
      sync_fault_start_tick = 0U;
      claw_state = CLAW_STATE_IDLE;
      return record_command_result(CLAW_RESULT_OK);

    case CLAW_COMMAND_SET_ZERO:
      if (claw_state == CLAW_STATE_MOVING)
      {
        return record_command_result(CLAW_RESULT_BUSY);
      }
      for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
      {
        motors[motor].position_counts = 0;
        motors[motor].start_counts = 0;
      }
      target_counts = 0;
      zero_calibrated = true;
      claw_state = (fault_mask == 0U) ? CLAW_STATE_IDLE : CLAW_STATE_FAULT;
      return record_command_result(CLAW_RESULT_OK);

    default:
      return record_command_result(CLAW_RESULT_INVALID);
  }
}

void ClawControl_HallEdgeIRQ(uint16_t gpio_pin_value)
{
  uint8_t motor;
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    uint8_t phase;
    bool pin_matches = false;
    for (phase = 0U; phase < 3U; ++phase)
    {
      if (hall_pin[motor][phase] == gpio_pin_value)
      {
        pin_matches = true;
      }
    }

    if (pin_matches)
    {
      uint8_t code = read_hall_code(motor);
      int8_t sector = hall_to_sector(code);
      int8_t previous = motors[motor].previous_sector;
      motors[motor].hall_code = code;

      if (sector < 0)
      {
        if (++motors[motor].invalid_edges >= 3U && claw_state == CLAW_STATE_MOVING)
        {
          latch_fault((uint8_t)(1U << motor));
        }
        return;
      }

      if (previous >= 0 && sector != previous)
      {
        int8_t difference = (int8_t)(sector - previous);
        int8_t raw_step = 0;
        int8_t logical_step;
        if ((difference == 1) || (difference == -5))
        {
          raw_step = 1;
        }
        else if ((difference == -1) || (difference == 5))
        {
          raw_step = -1;
        }

        if (raw_step == 0)
        {
          if (++motors[motor].invalid_edges >= 3U && claw_state == CLAW_STATE_MOVING)
          {
            latch_fault((uint8_t)(1U << motor));
          }
        }
        else
        {
          logical_step = (int8_t)(raw_step * hall_count_sign[motor]);
          motors[motor].position_counts += logical_step;
          motors[motor].last_hall_tick = HAL_GetTick();
          motors[motor].invalid_edges = 0U;
          if ((claw_state == CLAW_STATE_MOVING) &&
              ((int32_t)(HAL_GetTick() - motion_enable_tick) >= 0) &&
              (motors[motor].command_direction != 0) &&
              (logical_step != motors[motor].command_direction))
          {
            if (++motors[motor].wrong_direction_edges >= 3U)
            {
              latch_fault((uint8_t)(1U << motor));
            }
          }
          else
          {
            motors[motor].wrong_direction_edges = 0U;
          }
        }
      }
      motors[motor].previous_sector = sector;
      return;
    }
  }
}

void ClawControl_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t motor;
  uint8_t selected_count;
  int32_t progress_sum = 0;
  int32_t min_position = 0;
  int32_t max_position = 0;
  bool have_position = false;
  bool all_done = true;
  bool startup_boost_active;

  if ((claw_state == CLAW_STATE_MOVING) &&
      ((now - last_command_tick) > CLAW_COMMAND_WATCHDOG_MS))
  {
    latch_fault(CLAW_FAULT_COMM_TIMEOUT);
    return;
  }
  if ((now - last_control_tick) < CLAW_CONTROL_PERIOD_MS)
  {
    return;
  }
  last_control_tick = now;
  if (claw_state != CLAW_STATE_MOVING)
  {
    return;
  }
  if ((now - move_start_tick) > CLAW_MOVE_TIMEOUT_MS)
  {
    latch_fault(CLAW_FAULT_SYNC);
    return;
  }
  if ((int32_t)(now - motion_enable_tick) < 0)
  {
    return;
  }

  selected_count = active_motor_count(active_motor_mask);
  if (selected_count == 0U)
  {
    latch_fault(CLAW_FAULT_SYNC);
    return;
  }

  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    if ((active_motor_mask & (uint8_t)(1U << motor)) == 0U)
    {
      set_pwm(motor, 0U);
      continue;
    }
    int32_t error = target_counts - motors[motor].position_counts;
    int32_t progress = motors[motor].command_direction
                     * (motors[motor].position_counts - motors[motor].start_counts);
    progress_sum += progress;
    if (!have_position)
    {
      min_position = motors[motor].position_counts;
      max_position = motors[motor].position_counts;
      have_position = true;
    }
    else if (motors[motor].position_counts < min_position)
    {
      min_position = motors[motor].position_counts;
    }
    if (motors[motor].position_counts > max_position)
    {
      max_position = motors[motor].position_counts;
    }
    if ((motors[motor].command_direction * error) > CLAW_POSITION_DEADBAND_COUNTS)
    {
      all_done = false;
    }
  }

  if (all_done)
  {
    stop_all(true);
    claw_state = CLAW_STATE_HOLD;
    return;
  }

  if ((selected_count > 1U) &&
      ((max_position - min_position) > CLAW_SYNC_FAULT_COUNTS))
  {
    if (sync_fault_start_tick == 0U)
    {
      sync_fault_start_tick = now;
    }
    else if ((now - sync_fault_start_tick) > CLAW_SYNC_FAULT_TIME_MS)
    {
      latch_fault(CLAW_FAULT_SYNC);
      return;
    }
  }
  else
  {
    sync_fault_start_tick = 0U;
  }

  /* BRAKE is shared; a finger that arrives early is stopped with PWM = 0. */
  set_brake(false);
  startup_boost_active = ((int32_t)(now - startup_boost_end_tick) < 0);

  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    if ((active_motor_mask & (uint8_t)(1U << motor)) == 0U)
    {
      set_pwm(motor, 0U);
      continue;
    }
    int32_t error = target_counts - motors[motor].position_counts;
    int32_t progress = motors[motor].command_direction
                     * (motors[motor].position_counts - motors[motor].start_counts);
    int32_t average_progress = progress_sum / (int32_t)selected_count;
    int32_t correction = (average_progress - progress) * CLAW_SYNC_KP_DUTY_PER_COUNT;
    int32_t duty = requested_base_duty;

    if (startup_boost_active && (duty < (int32_t)CLAW_PWM_START_BOOST_PERMILLE))
    {
      duty = CLAW_PWM_START_BOOST_PERMILLE;
    }

    if ((motors[motor].command_direction * error) <= CLAW_POSITION_DEADBAND_COUNTS)
    {
      set_pwm(motor, 0U);
      continue;
    }

    if ((now - motors[motor].last_hall_tick) > CLAW_STALL_TIMEOUT_MS)
    {
      latch_fault((uint8_t)(1U << motor));
      return;
    }

    if ((abs_i32(error) <= CLAW_APPROACH_WINDOW_COUNTS) &&
        (duty > (int32_t)CLAW_PWM_APPROACH_PERMILLE))
    {
      duty = CLAW_PWM_APPROACH_PERMILLE;
    }
    if (correction > CLAW_SYNC_CORRECTION_MAX_PERMILLE)
    {
      correction = CLAW_SYNC_CORRECTION_MAX_PERMILLE;
    }
    else if (correction < -CLAW_SYNC_CORRECTION_MAX_PERMILLE)
    {
      correction = -CLAW_SYNC_CORRECTION_MAX_PERMILLE;
    }
    duty += correction;
    if (duty < (int32_t)CLAW_PWM_MIN_RUN_PERMILLE)
    {
      duty = CLAW_PWM_MIN_RUN_PERMILLE;
    }
    if (duty > (int32_t)CLAW_PWM_SAFE_MAX_PERMILLE)
    {
      duty = CLAW_PWM_SAFE_MAX_PERMILLE;
    }
    set_pwm(motor, (uint16_t)duty);
  }
}

void ClawControl_GetStatus(ClawStatus *status)
{
  uint32_t key;
  uint8_t motor;
  uint8_t status_motor_mask;
  int32_t min_position = 0;
  int32_t max_position = 0;
  bool have_position = false;
  if (status == NULL)
  {
    return;
  }

  key = irq_lock();
  status->state = claw_state;
  status->fault_mask = fault_mask;
  status->last_command_sequence = last_command_sequence;
  status->last_command_result = last_command_result;
  status->target_counts = target_counts;
  status_motor_mask = (claw_state == CLAW_STATE_MOVING) ?
                      active_motor_mask :
                      (uint8_t)((1U << CLAW_MOTOR_COUNT) - 1U);
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    status->position_counts[motor] = motors[motor].position_counts;
    status->hall_code[motor] = motors[motor].hall_code;
    status->duty_permille[motor] = motors[motor].duty_permille;
    if ((status_motor_mask & (uint8_t)(1U << motor)) == 0U)
    {
      continue;
    }
    if (!have_position)
    {
      min_position = motors[motor].position_counts;
      max_position = motors[motor].position_counts;
      have_position = true;
    }
    else if (motors[motor].position_counts < min_position)
    {
      min_position = motors[motor].position_counts;
    }
    if (motors[motor].position_counts > max_position)
    {
      max_position = motors[motor].position_counts;
    }
  }
  status->last_command_age_ms = HAL_GetTick() - last_command_tick;
  irq_unlock(key);
  status->synchronization_error_cdeg = clamp_i16(
      have_position ?
      (ClawControl_CountsToAngleMilliDeg(max_position - min_position) / 10L) : 0L);
}

static void write_i16_le(uint8_t *data, int16_t value)
{
  uint16_t raw = (uint16_t)value;
  data[0] = (uint8_t)raw;
  data[1] = (uint8_t)(raw >> 8);
}

void ClawControl_BuildPositionFrame(uint8_t data[8])
{
  ClawStatus status;
  uint8_t motor;
  ClawControl_GetStatus(&status);
  data[0] = CLAW_PROTOCOL_VERSION;
  data[1] = (uint8_t)status.state;
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    int16_t angle_cdeg = clamp_i16(
        ClawControl_CountsToAngleMilliDeg(status.position_counts[motor]) / 10L);
    write_i16_le(&data[2U + (2U * motor)], angle_cdeg);
  }
}

void ClawControl_BuildStatusFrame(uint8_t data[8])
{
  ClawStatus status;
  uint32_t age_10ms;
  ClawControl_GetStatus(&status);
  age_10ms = status.last_command_age_ms / 10U;
  data[0] = CLAW_PROTOCOL_VERSION;
  data[1] = status.last_command_sequence;
  data[2] = (uint8_t)status.state;
  data[3] = status.fault_mask;
  write_i16_le(&data[4], status.synchronization_error_cdeg);
  data[6] = (age_10ms > 255U) ? 255U : (uint8_t)age_10ms;
  data[7] = (uint8_t)(status.last_command_result & 0x0FU);
  if (status.state == CLAW_STATE_HOLD)
  {
    data[7] |= 0x80U;
  }
}

void ClawControl_BuildDiagnosticFrame(uint8_t data[8])
{
  ClawStatus status;
  uint8_t motor;
  ClawControl_GetStatus(&status);
  data[0] = CLAW_PROTOCOL_VERSION;
  for (motor = 0U; motor < CLAW_MOTOR_COUNT; ++motor)
  {
    data[1U + motor] = status.hall_code[motor];
    data[4U + motor] = (uint8_t)(status.duty_permille[motor] / 4U);
  }
  data[7] = diagnostic_counter++;
}

bool ClawControl_ConsumeNewFault(void)
{
  bool pending;
  uint32_t key = irq_lock();
  pending = new_fault_pending;
  new_fault_pending = false;
  irq_unlock(key);
  return pending;
}
