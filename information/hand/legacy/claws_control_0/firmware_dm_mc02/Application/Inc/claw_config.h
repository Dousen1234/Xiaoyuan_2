#ifndef CLAW_CONFIG_H
#define CLAW_CONFIG_H

#define CLAW_MOTOR_COUNT                       3U
#define CLAW_MOTOR_POLE_PAIRS                  1U
#define CLAW_TOTAL_GEAR_RATIO_X1000            628500U
#define CLAW_PWM_PERIOD_TICKS                  24000U

#define CLAW_CONTROL_PERIOD_MS                 10U
#define CLAW_DIRECTION_SETTLE_MS               20U
#define CLAW_START_BOOST_MS                   400U
#define CLAW_COMMAND_WATCHDOG_MS               500U
#define CLAW_STALL_TIMEOUT_MS                  800U
#define CLAW_MOVE_TIMEOUT_MS                   15000U

#define CLAW_PWM_MIN_RUN_PERMILLE             200U
#define CLAW_PWM_SAFE_MAX_PERMILLE            700U
#define CLAW_PWM_DEFAULT_PERMILLE             200U
#define CLAW_PWM_START_BOOST_PERMILLE         250U
#define CLAW_PWM_APPROACH_PERMILLE            200U
#define CLAW_APPROACH_WINDOW_COUNTS            4L
#define CLAW_POSITION_DEADBAND_COUNTS           1L
#define CLAW_SYNC_KP_DUTY_PER_COUNT            12L
#define CLAW_SYNC_CORRECTION_MAX_PERMILLE      80L
/* Initial claw commissioning: allow gearbox/underactuated speed mismatch
 * while retaining the per-motor 800 ms no-Hall stall protection. */
#define CLAW_SYNC_FAULT_COUNTS                 150L
#define CLAW_SYNC_FAULT_TIME_MS                2000U

#define CLAW_MIN_TARGET_MDEG                   0L
#define CLAW_MAX_TARGET_MDEG                   120000L
/* Before the user confirms the physical open limit and sends zero, allow
 * only a conservative negative commissioning range. */
#define CLAW_PREZERO_MIN_TARGET_MDEG           (-30000L)
#define CLAW_DEFAULT_SPEED_DRPM                40U
#define CLAW_MIN_SPEED_DRPM                    40U
#define CLAW_MAX_SPEED_DRPM                   170U

#define CLAW_POSITION_FEEDBACK_PERIOD_MS       20U
#define CLAW_STATUS_FEEDBACK_PERIOD_MS         100U
#define CLAW_DIAGNOSTIC_FEEDBACK_PERIOD_MS     500U

#define CLAW_HALL_SEQUENCE_0                   0x1U
#define CLAW_HALL_SEQUENCE_1                   0x5U
#define CLAW_HALL_SEQUENCE_2                   0x4U
#define CLAW_HALL_SEQUENCE_3                   0x6U
#define CLAW_HALL_SEQUENCE_4                   0x2U
#define CLAW_HALL_SEQUENCE_5                   0x3U

/* Change per motor after low-speed commissioning if mechanics or wiring invert it. */
#define CLAW_M1_HALL_COUNT_SIGN                1
#define CLAW_M2_HALL_COUNT_SIGN                1
#define CLAW_M3_HALL_COUNT_SIGN               -1
#define CLAW_POSITIVE_DIR_PULLS_LOW            1U
/* Tested driver buzzes/holds when active-low BRAK is asserted. */
#define CLAW_ACTIVE_BRAKE_ENABLED              0U

#endif /* CLAW_CONFIG_H */
