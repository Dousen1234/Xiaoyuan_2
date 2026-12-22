#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

/* ECU16024H12-S104-PG16M-0021 plus the external 30:1 worm gearbox. */
#define MOTOR_POLE_PAIRS                    1U
#define MOTOR_BUILTIN_GEAR_RATIO_X1000      20950U
#define MOTOR_EXTERNAL_GEAR_RATIO_X1000     30000U
#define MOTOR_GEAR_RATIO_X1000              628500U
/* Final module output no-load speed: 728 / 30 = 24.27 rpm (x100 units). */
#define MOTOR_NO_LOAD_OUTPUT_RPM_X100       2427U

/*
 * The 100 W Hall driver accepts a 3 V to 5 V PWM input at 1 kHz to 20 kHz.
 * TIM2 runs from 240 MHz; ARR=23999 gives a 10 kHz PWM signal on PA0.
 * Duty input units are permille: 0=0%, 100=10%, ..., 1000=100%.
 *
 * Approximate 12 V no-load mapping at the final worm-gear output shaft
 * (load and friction make the real speed lower):
 *   duty=100 -> final output  2.43 rpm, motor about 1525 rpm
 *   duty=200 -> final output  4.85 rpm, motor about 3050 rpm
 *   duty=300 -> final output  7.28 rpm, motor about 4575 rpm
 *   duty=400 -> final output  9.71 rpm, motor about 6100 rpm
 *   duty=500 -> final output 12.14 rpm, motor about 7625 rpm
 *   duty=600 -> final output 14.56 rpm, motor about 9150 rpm
 * Motor_DutyPermilleToEstimatedOutputRpm() implements this estimate.
 */
#define MOTOR_PWM_PERIOD_TICKS              24000U
#define MOTOR_PWM_MIN_RUN_PERMILLE          200U
#define MOTOR_PWM_SAFE_MAX_PERMILLE         700U
#define MOTOR_START_BOOST_PERMILLE          250U
#define MOTOR_START_BOOST_MS                400U
/* Fixed-duty calibration command range. Keep this deliberately narrow while
 * characterizing one assembled module; 100=10%, 300=30%. */
#define MOTOR_CAL_DUTY_MIN_PERMILLE         100U
#define MOTOR_CAL_DUTY_MAX_PERMILLE         300U
/* Active-low BRAK caused sustained buzzing/holding on the tested driver.
 * Keep it released for this diagnostic demo; stopping is PWM-off/coast. */
#define MOTOR_ACTIVE_BRAKE_ENABLED           0U
/* 30 deg per 0.5 s at the final output shaft equals 60 deg/s or 10 rpm.
 * Angle moves use the same
 * Hall speed feedback as continuous mode, then cut PWM at the target count. */
#define MOTOR_ANGLE_TARGET_OUTPUT_RPM       10U

/*
 * Motor_StartContinuousRpm() input is the FINAL module output-shaft rpm,
 * after both the built-in 20.95:1 gearbox and the external 30:1 worm gearbox.
 * Continuous command magnitude range: 4..17 final-output rpm. At the 70%
 * safe PWM ceiling the nominal estimate is about 17 rpm. The 20% floor
 * is based on one module: 15% was unstable, 14% stalled, and 18% still had
 * occasional minor mechanical hesitation.
 *   4 output rpm -> about 2514 motor rpm
 *   6 output rpm -> about 3771 motor rpm
 */
#define MOTOR_CONTINUOUS_RPM_MIN            4U
#define MOTOR_CONTINUOUS_RPM_MAX            17U
#define MOTOR_CONTINUOUS_RPM_DEFAULT        4U
#define MOTOR_SPEED_CONTROL_PERIOD_MS       100U
#define MOTOR_SPEED_DEADBAND_RPM            1U
#define MOTOR_SPEED_CONTROL_DIVISOR         4L
#define MOTOR_DIAGNOSTIC_PERIOD_MS          500U

/* Conservative software protection; the selected driver has no motor-level current limit. */
#define MOTOR_STALL_TIMEOUT_MS              800U
#define MOTOR_INVALID_HALL_FILTER_MS         20U
#define MOTOR_MOVE_TIMEOUT_MS               15000U
#define MOTOR_STOP_COAST_MS                 250U
#define MOTOR_MAX_LOGICAL_TRAVEL_MDEG       360000L

/*
 * Positive Hall sequence for the common 120-degree Hall/phase convention.
 * Hall code bit assignment is H1->bit0, H2->bit1, H3->bit2.
 * Verify this table at low duty during the first powered test. If the motor
 * chatters or turns opposite to the commanded count direction, stop and
 * correct this sequence and/or the phase wiring before raising the duty.
 */
#define MOTOR_HALL_SEQUENCE_0               0x1U
#define MOTOR_HALL_SEQUENCE_1               0x5U
#define MOTOR_HALL_SEQUENCE_2               0x4U
#define MOTOR_HALL_SEQUENCE_3               0x6U
#define MOTOR_HALL_SEQUENCE_4               0x2U
#define MOTOR_HALL_SEQUENCE_5               0x3U

#define MOTOR_BUTTON_DEBOUNCE_MS            30U
#define MOTOR_BUTTON_DOUBLE_CLICK_MS        350U
#define MOTOR_BUTTON_LONG_PRESS_MS          900U

/* UI presets selected by a short press. */
#define MOTOR_DEMO_ANGLE_1_MDEG             30000L
#define MOTOR_DEMO_ANGLE_2_MDEG             60000L
#define MOTOR_DEMO_ANGLE_3_MDEG             90000L
#define MOTOR_DEMO_SPEED_1_RPM              4U
#define MOTOR_DEMO_SPEED_2_RPM              6U
#define MOTOR_DEMO_SPEED_3_RPM              8U

/*
 * Physical test connectors with the DM-MC02 IO expansion board:
 *   PA0  direct 2.54 mm PWM header -> driver PWM
 *   PE13 direct 2.54 mm PWM header -> driver DIR
 *   H8-1 / PE14                  -> driver BRAKE
 *   H8-2 / PC12                  -> motor Hall H3 branch
 *   H8-3 / PC11                  -> driver FG diagnostic output
 *   H9-1 / PD15                  -> motor Hall H1 branch
 *   H9-2 / PD14                  -> motor Hall H2 branch
 *   H9-3 / GND                   -> common signal ground
 *
 * DIR and BRAKE use PE13/PE14, configured as open-drain outputs.
 * GPIO RESET pulls the driver input low; GPIO SET releases it to the driver's
 * measured internal 5 V pull-up. No external transistor or resistor is assumed.
 * The default released DIR input is treated as the positive direction.
 */
#define MOTOR_POSITIVE_DIRECTION_PULLS_DIR_LOW  0U

#endif /* MOTOR_CONFIG_H */
