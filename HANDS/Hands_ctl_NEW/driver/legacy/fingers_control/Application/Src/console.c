#include "console.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "motor_config.h"
#include "motor_control.h"
#include "usart.h"
#include "usb_device.h"

#define CONSOLE_LINE_SIZE 48U
#define CONSOLE_FIRMWARE_VERSION "2026-09-12-cdc12"
/* The current demo uses USB CDC for commands. Keep the unconnected PA10 UART
   input disabled so a floating backup connector cannot corrupt USB lines. */
#define CONSOLE_UART_RX_ENABLED 0U

#if (CONSOLE_UART_RX_ENABLED == 1U)
static uint8_t rx_byte;
#endif
static char rx_line[CONSOLE_LINE_SIZE];
static volatile uint32_t rx_length;
static volatile bool line_ready;

static const char *state_name(MotorStateTypeDef state)
{
  static const char *const names[] =
  {
    "idle", "continuous", "duty_cal", "moving", "stopping", "reached", "fault"
  };
  return ((uint32_t)state < (sizeof(names) / sizeof(names[0]))) ? names[state] : "unknown";
}

static const char *fault_name(MotorFaultTypeDef fault)
{
  static const char *const names[] =
  {
    "none", "invalid_hall", "hall_sequence", "wrong_direction",
    "stall", "move_timeout"
  };
  return ((uint32_t)fault < (sizeof(names) / sizeof(names[0]))) ? names[fault] : "unknown";
}

static const char *result_name(MotorResultTypeDef result)
{
  static const char *const names[] =
  {
    "ok", "busy", "fault", "range", "angle_below_resolution", "invalid_argument"
  };
  return ((uint32_t)result < (sizeof(names) / sizeof(names[0]))) ? names[result] : "unknown";
}

void Console_Print(const char *text)
{
  if (text != NULL)
  {
    uint32_t length = (uint32_t)strlen(text);
    (void)USB_CDC_Write((const uint8_t *)text, length);
    (void)HAL_UART_Transmit(&huart1, (const uint8_t *)text, (uint16_t)length, 100U);
  }
}

void Console_ReceiveByte(uint8_t byte)
{
  if ((byte == '\r') || (byte == '\n'))
  {
    if ((rx_length > 0U) && !line_ready)
    {
      line_ready = true;
    }
  }
  else if (!line_ready && (rx_length < (CONSOLE_LINE_SIZE - 1U)))
  {
    rx_line[rx_length++] = (char)byte;
  }
}

static bool parse_millidegrees(const char *text, int32_t *value)
{
  int64_t whole = 0;
  int32_t fraction = 0;
  int32_t fraction_scale = 100;
  int32_t sign = 1;
  bool saw_digit = false;

  while ((*text == ' ') || (*text == '\t'))
  {
    ++text;
  }
  if ((*text == '+') || (*text == '-'))
  {
    if (*text == '-')
    {
      sign = -1;
    }
    ++text;
  }

  while ((*text >= '0') && (*text <= '9'))
  {
    saw_digit = true;
    whole = (whole * 10) + (*text - '0');
    if (whole > 1000000LL)
    {
      return false;
    }
    ++text;
  }

  if (*text == '.')
  {
    ++text;
    while ((*text >= '0') && (*text <= '9'))
    {
      saw_digit = true;
      if (fraction_scale > 0)
      {
        fraction += (*text - '0') * fraction_scale;
        fraction_scale /= 10;
      }
      ++text;
    }
  }

  while ((*text == ' ') || (*text == '\t'))
  {
    ++text;
  }
  if (!saw_digit || (*text != '\0'))
  {
    return false;
  }

  whole = (whole * 1000LL) + fraction;
  whole *= sign;
  if ((whole > INT32_MAX) || (whole < INT32_MIN))
  {
    return false;
  }
  *value = (int32_t)whole;
  return true;
}

static bool parse_output_rpm(const char *text, uint16_t *value)
{
  uint32_t rpm = 0U;
  bool saw_digit = false;

  while ((*text == ' ') || (*text == '\t'))
  {
    ++text;
  }
  while ((*text >= '0') && (*text <= '9'))
  {
    saw_digit = true;
    rpm = (rpm * 10U) + (uint32_t)(*text - '0');
    if (rpm > UINT16_MAX)
    {
      return false;
    }
    ++text;
  }
  while ((*text == ' ') || (*text == '\t'))
  {
    ++text;
  }
  if (!saw_digit || (*text != '\0'))
  {
    return false;
  }
  *value = (uint16_t)rpm;
  return true;
}

static bool parse_signed_rpm(const char *text, int16_t *value)
{
  int32_t rpm = 0;
  int32_t sign = 1;
  bool saw_digit = false;

  while ((*text == ' ') || (*text == '\t'))
  {
    ++text;
  }
  if ((*text == '+') || (*text == '-'))
  {
    sign = (*text == '-') ? -1 : 1;
    ++text;
  }
  while ((*text >= '0') && (*text <= '9'))
  {
    saw_digit = true;
    rpm = (rpm * 10) + (*text - '0');
    if (rpm > 32768)
    {
      return false;
    }
    ++text;
  }
  while ((*text == ' ') || (*text == '\t'))
  {
    ++text;
  }
  rpm *= sign;
  if (!saw_digit || (*text != '\0') || (rpm < INT16_MIN) || (rpm > INT16_MAX))
  {
    return false;
  }
  *value = (int16_t)rpm;
  return true;
}

void Console_PrintStatus(void)
{
  MotorStatusTypeDef status;
  char buffer[320];
  int32_t position_mdeg;
  int32_t target_mdeg;
  uint32_t fg_rise_per_motor_rev_x1000 = 0U;
  uint32_t fg_edge_per_motor_rev_x1000 = 0U;

  Motor_GetStatus(&status);
  position_mdeg = Motor_CountsToAngleMilliDeg(status.position_counts);
  target_mdeg = Motor_CountsToAngleMilliDeg(status.target_counts);
  if (status.hall_valid_edges != 0U)
  {
    uint64_t numerator = (uint64_t)status.fg_rising_edges * 6000ULL;
    numerator += status.hall_valid_edges / 2U;
    fg_rise_per_motor_rev_x1000 = (uint32_t)(numerator / status.hall_valid_edges);
    numerator = (uint64_t)(status.fg_rising_edges + status.fg_falling_edges) * 6000ULL;
    numerator += status.hall_valid_edges / 2U;
    fg_edge_per_motor_rev_x1000 = (uint32_t)(numerator / status.hall_valid_edges);
  }
  (void)snprintf(buffer, sizeof(buffer),
                 "state=%s fault=%s hall=%u count=%ld target=%ld pos_mdeg=%ld target_mdeg=%ld "
                 "dir=%d duty=%u/1000 duty_est_out_rpm=%u target_out_rpm=%d measured_out_rpm=%u move_ms=%lu\r\n",
                 state_name(status.state), fault_name(status.fault), status.hall_code,
                 (long)status.position_counts, (long)status.target_counts,
                 (long)position_mdeg, (long)target_mdeg, (int)status.direction, status.duty_permille,
                 Motor_DutyPermilleToEstimatedOutputRpm(status.duty_permille),
                 (int)status.target_output_rpm, status.measured_output_rpm,
                 (unsigned long)status.last_move_elapsed_ms);
  Console_Print(buffer);
  (void)snprintf(buffer, sizeof(buffer),
                 "diag fg_level=%u fg_rise=%lu fg_fall=%lu fg_rise_hz=%lu fg_edge_hz=%lu "
                 "hall_irq=%lu hall_valid=%lu hall_invalid=%lu fg_rise_per_motor_rev_x1000=%lu "
                 "fg_edge_per_motor_rev_x1000=%lu\r\n",
                 status.fg_level, (unsigned long)status.fg_rising_edges,
                 (unsigned long)status.fg_falling_edges, (unsigned long)status.fg_rising_hz,
                 (unsigned long)status.fg_total_edge_hz, (unsigned long)status.hall_irq_edges,
                 (unsigned long)status.hall_valid_edges, (unsigned long)status.hall_invalid_edges,
                 (unsigned long)fg_rise_per_motor_rev_x1000,
                 (unsigned long)fg_edge_per_motor_rev_x1000);
  Console_Print(buffer);
}

static void print_help(void)
{
  Console_Print("Commands:\r\n"
                "  v <rpm>  signed final output speed: -17..-4 or 4..17 rpm\r\n"
                "  u <duty> fixed-duty calibration, range 100..300 (100=10%)\r\n"
                "  r <deg>  move relative, e.g. r 90\r\n"
                "  a <deg>  move to logical absolute angle\r\n"
                "  z        set current position as logical zero\r\n"
                "  s        request a controlled stop\r\n"
                "  c        clear a latched fault\r\n"
                "  d        reset FG/Hall diagnostic counters\r\n"
                "  p        print status\r\n"
                "  h or ?   print this help\r\n"
                "  i        print firmware version\r\n"
                "USER KEY: short=next preset, double=mode, long=start/stop or clear fault\r\n"
                "Power-up is safe idle; a long press (or an explicit v/r/a command) starts motion.\r\n");
}

static void process_line(char *line)
{
  MotorResultTypeDef result;
  int32_t angle_mdeg;
  uint16_t output_rpm;
  int16_t signed_output_rpm;
  char response[64];

  while ((*line == ' ') || (*line == '\t'))
  {
    ++line;
  }

  /* Handle ASCII '?' explicitly before the switch. This also gives a direct
     check that the USB CDC receive path delivered byte 0x3F unchanged. */
  if ((uint8_t)*line == 0x3FU)
  {
    print_help();
    return;
  }

  switch (*line)
  {
    case 'v':
    case 'V':
      if (!parse_signed_rpm(line + 1, &signed_output_rpm))
      {
        Console_Print("error: expected signed integer rpm (-17..-4 or 4..17)\r\n");
        break;
      }
      result = Motor_SetContinuousRpm(signed_output_rpm);
      (void)snprintf(response, sizeof(response), "continuous speed: %s\r\n", result_name(result));
      Console_Print(response);
      Console_PrintStatus();
      break;

    case 'u':
    case 'U':
      if (!parse_output_rpm(line + 1, &output_rpm))
      {
        Console_Print("error: expected duty permille 100..300\r\n");
        break;
      }
      result = Motor_SetCalibrationDuty(output_rpm);
      (void)snprintf(response, sizeof(response), "fixed duty: %s\r\n", result_name(result));
      Console_Print(response);
      Console_PrintStatus();
      break;

    case 'r':
    case 'R':
      if (!parse_millidegrees(line + 1, &angle_mdeg))
      {
        Console_Print("error: expected angle in degrees\r\n");
        break;
      }
      result = Motor_MoveRelativeMilliDeg(angle_mdeg);
      (void)snprintf(response, sizeof(response), "relative: %s\r\n", result_name(result));
      Console_Print(response);
      Console_PrintStatus();
      break;

    case 'a':
    case 'A':
      if (!parse_millidegrees(line + 1, &angle_mdeg))
      {
        Console_Print("error: expected angle in degrees\r\n");
        break;
      }
      result = Motor_MoveToMilliDeg(angle_mdeg);
      (void)snprintf(response, sizeof(response), "absolute: %s\r\n", result_name(result));
      Console_Print(response);
      Console_PrintStatus();
      break;

    case 'z':
    case 'Z':
      Motor_SetLogicalZero();
      Console_Print("logical zero set\r\n");
      Console_PrintStatus();
      break;

    case 's':
    case 'S':
      Motor_Stop();
      Console_Print("stopped\r\n");
      Console_PrintStatus();
      break;

    case 'c':
    case 'C':
      result = Motor_ClearFault();
      (void)snprintf(response, sizeof(response), "clear fault: %s\r\n", result_name(result));
      Console_Print(response);
      Console_PrintStatus();
      break;

    case 'p':
    case 'P':
      Console_PrintStatus();
      break;

    case 'd':
    case 'D':
      Motor_ResetDiagnostics();
      Console_Print("diagnostic counters reset\r\n");
      Console_PrintStatus();
      break;

    case 'h':
    case 'H':
      print_help();
      break;

    case 'i':
    case 'I':
      Console_Print("firmware=" CONSOLE_FIRMWARE_VERSION "\r\n");
      break;

    case '\0':
      break;

    default:
      (void)snprintf(response, sizeof(response),
                     "error: unknown first=0x%02X len=%u; enter h for help\r\n",
                     (unsigned int)(uint8_t)*line, (unsigned int)strlen(line));
      Console_Print(response);
      break;
  }
}

void Console_Init(void)
{
  rx_length = 0U;
  line_ready = false;
  Console_Print("\r\nECU16024H12 + 30:1 worm gearbox diagnostic demo ready; output is OFF\r\n"
                "firmware=" CONSOLE_FIRMWARE_VERSION "\r\n");
  print_help();
  Console_PrintStatus();
#if (CONSOLE_UART_RX_ENABLED == 1U)
  if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
#endif
}

void Console_Process(void)
{
  char local_line[CONSOLE_LINE_SIZE];
  uint32_t length;
  uint32_t primask;

  USB_CDC_Process();

  if (!line_ready)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  length = rx_length;
  if (length >= CONSOLE_LINE_SIZE)
  {
    length = CONSOLE_LINE_SIZE - 1U;
  }
  memcpy(local_line, rx_line, length);
  local_line[length] = '\0';
  rx_length = 0U;
  line_ready = false;
  if (primask == 0U)
  {
    __enable_irq();
  }

  process_line(local_line);
}

#if (CONSOLE_UART_RX_ENABLED == 1U)
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    Console_ReceiveByte(rx_byte);
    (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);
  }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);
  }
}
#endif
