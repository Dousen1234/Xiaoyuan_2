#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

typedef enum
{
  MOTOR_STATE_IDLE = 0,
  MOTOR_STATE_CONTINUOUS,
  MOTOR_STATE_DUTY_CALIBRATION,
  MOTOR_STATE_MOVING,
  MOTOR_STATE_STOPPING,
  MOTOR_STATE_TARGET_REACHED,
  MOTOR_STATE_FAULT
} MotorStateTypeDef;

typedef enum
{
  MOTOR_FAULT_NONE = 0,
  MOTOR_FAULT_INVALID_HALL,
  MOTOR_FAULT_HALL_SEQUENCE,
  MOTOR_FAULT_WRONG_DIRECTION,
  MOTOR_FAULT_STALL,
  MOTOR_FAULT_MOVE_TIMEOUT
} MotorFaultTypeDef;

typedef enum
{
  MOTOR_RESULT_OK = 0,
  MOTOR_RESULT_BUSY,
  MOTOR_RESULT_FAULT,
  MOTOR_RESULT_RANGE,
  MOTOR_RESULT_TOO_SMALL,
  MOTOR_RESULT_INVALID_ARGUMENT
} MotorResultTypeDef;

typedef struct
{
  MotorStateTypeDef state;
  MotorFaultTypeDef fault;
  int32_t position_counts;
  int32_t target_counts;
  uint8_t hall_code;
  int8_t direction;
  uint16_t duty_permille;
  int16_t target_output_rpm;
  uint16_t measured_output_rpm;
  uint32_t last_move_elapsed_ms;
  uint8_t fg_level;
  uint32_t fg_rising_edges;
  uint32_t fg_falling_edges;
  uint32_t fg_rising_hz;
  uint32_t fg_total_edge_hz;
  uint32_t hall_irq_edges;
  uint32_t hall_valid_edges;
  uint32_t hall_invalid_edges;
} MotorStatusTypeDef;

void Motor_ControlInit(void);
void Motor_ControlTask(void);
void Motor_HallEdgeIRQ(void);
void Motor_FgEdgeIRQ(void);
void Motor_ResetDiagnostics(void);

MotorResultTypeDef Motor_MoveRelativeMilliDeg(int32_t angle_mdeg);
MotorResultTypeDef Motor_MoveToMilliDeg(int32_t angle_mdeg);
MotorResultTypeDef Motor_StartContinuousRpm(int16_t output_rpm);
MotorResultTypeDef Motor_SetContinuousRpm(int16_t output_rpm);
MotorResultTypeDef Motor_SetCalibrationDuty(uint16_t duty_permille);
void Motor_Stop(void);
MotorResultTypeDef Motor_ClearFault(void);
void Motor_SetLogicalZero(void);
void Motor_GetStatus(MotorStatusTypeDef *status);

int32_t Motor_AngleMilliDegToCounts(int32_t angle_mdeg);
int32_t Motor_CountsToAngleMilliDeg(int32_t counts);
uint16_t Motor_DutyPermilleToEstimatedOutputRpm(uint16_t duty_permille);
uint16_t Motor_OutputRpmToEstimatedMotorRpm(uint16_t output_rpm);

#endif /* MOTOR_CONTROL_H */
