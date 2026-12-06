/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "bsp_system.h"
#include "stepmotor.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef enum
{
	STEP_WAIT_NONE = 0,
	STEP_WAIT_POSITION,
	STEP_WAIT_ENABLE,
	STEP_WAIT_MOVE
} StepWait_t;

typedef enum
{
	BALL_TASK_IDLE = 0,
	BALL_TASK_TO_PLUS_5,
	BALL_TASK_TO_MINUS_5,
	BALL_TASK_HOLD_MINUS_5
} BallTaskState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define STEP_DRIVER_BOOT_DELAY_MS          2000U
#define STEP_LINK_RETRY_DELAY_MS            500U
#define STEP_RESPONSE_TIMEOUT_MS            100U
#define STEP_MOVE_RESPONSE_TIMEOUT_MS       300U
#define STEP_POSITION_QUERY_PERIOD_MS       200U
#define STEP_POSITION_FRESH_TIMEOUT_MS      300U
#define STEP_COMMAND_PERIOD_MS               50U
#define STEP_COMMAND_DEADBAND_DEG           0.40f
#define STEP_SPEED_RPM                       30U
#define STEP_ACCELERATION                     0U

#define BALL_CONTROL_PERIOD_MS               20U
#define BALL_OLED_PERIOD_MS                 100U
#define BALL_KEY_MESSAGE_HOLD_MS           1500U
#define BALL_VALID_FRAMES_TO_ARM              5U
#define BALL_VALID_FRAMES_TO_RESUME           3U
#define BALL_START_POSITION_LIMIT_CM        1.0f
#define BALL_START_RAW_LIMIT_CM             1.5f
#define BALL_START_SPEED_LIMIT_CMPS         3.0f
#define BALL_EDGE_LIMIT_CM                 10.0f
#define BALL_TASK_TARGET_CM                 5.0f
#define BALL_TASK_PLUS_WINDOW_CM            0.72f
#define BALL_TASK_PLUS_SPEED_CMPS           2.60f
#define BALL_TASK_PLUS_SETTLE_MS              60U
#define BALL_TASK_FINAL_WINDOW_CM           0.76613f
#define BALL_TASK_FINAL_LONG_SPEED_CMPS     2.24019f
#define BALL_TASK_FINAL_SETTLE_MS             300U
#define BALL_TASK_TIMEOUT_MS                5000U
#define BALL_MOTOR_LIMIT_DEG               14.0f
#define BALL_MOTOR_ARM_LIMIT_DEG            3.0f
#define BALL_MOTOR_FAULT_LIMIT_DEG         25.0f

/*
 * H11 task-3 controller for the replacement ball-rod linkage.
 *
 * The new mechanism uses a 35 mm crank instead of the old 23 mm crank.
 * More importantly, the H08 hardware recording proved that its actuator sign
 * is reversed: a command intended to move the ball to +5 cm sent it left to
 * -11.06 cm.  H10 therefore controls motor angle directly from position error
 * and a 50-70 ms windowed velocity estimate.  A simulation-tuned outer
 * velocity profile handles transit, while the hardware-exercised H10 2.0/1.6
 * law captures each scoring point.  A separate 120 ms velocity estimate is
 * used only for the final stability decision.
 */
#define BALL_PROFILE_KP_DEG_PER_CM            1.14652f
#define BALL_PROFILE_KV_DEG_PER_CMPS          4.84786f
#define BALL_PROFILE_VMAX_PLUS_CMPS           6.66989f
#define BALL_PROFILE_VMAX_MINUS_CMPS          7.36822f
#define BALL_PROFILE_BRAKE_PLUS_CMPS2         2.29127f
#define BALL_PROFILE_BRAKE_MINUS_CMPS2        2.24966f
#define BALL_PROFILE_STOP_MARGIN_CM           0.63195f
#define BALL_PROFILE_FRICTION_FF_DEG          1.45257f
#define BALL_PROFILE_RELATIVE_LIMIT_DEG      10.0f
#define BALL_TERMINAL_DISTANCE_CM             0.56029f
#define BALL_TERMINAL_LIMIT_DEG               6.62450f
#define BALL_TERMINAL_KP_DEG_PER_CM           2.00f
#define BALL_TERMINAL_KD_DEG_PER_CMPS         1.60f
#define BALL_HOLD_DEADBAND_CM                 0.55f
#define BALL_HOLD_LONG_SPEED_CMPS             1.40f
#define BALL_HOLD_INTEGRAL_GAIN               0.92965f
#define BALL_HOLD_INTEGRAL_LIMIT_DEG          1.77158f
#define BALL_MOTOR_FROM_CONTROL_SIGN          1.0f
#define BALL_LEVEL_COMMAND_DEG                -3.25f
#define BALL_LEVEL_REPORTED_DEG                3.25f
#define BALL_MOTOR_SLEW_DEG_PER_SECOND      160.0f
#define BALL_STATIC_ERROR_CM                 0.32f
#define BALL_STATIC_SPEED_CMPS               0.75f
#define BALL_STATIC_MIN_POSITIVE_DEG          6.31718f
#define BALL_STATIC_MIN_NEGATIVE_DEG          4.40968f

/*
 * K230-H08I supplies about 57 fresh measurements per second.  A 60 ms
 * velocity window is therefore normally three or four camera frames.  The
 * timestamp search tolerates frame jitter and keeps the derivative horizon
 * close to the successful high-frame-rate reference method.
 */
#define BALL_POSITION_FILTER_ALPHA           0.65f
#define BALL_SPEED_FILTER_ALPHA              0.40f
#define BALL_LONG_SPEED_FILTER_ALPHA         0.30f
#define BALL_FILTER_MAX_RAW_SPEED_CMPS      40.0f
#define BALL_FILTER_MAX_LONG_SPEED_CMPS     30.0f
#define BALL_SPEED_HISTORY_SIZE              10U
#define BALL_SPEED_WINDOW_TARGET_MS          60U
#define BALL_SPEED_WINDOW_MIN_MS             45U
#define BALL_SPEED_WINDOW_MAX_MS             85U
#define BALL_LONG_SPEED_WINDOW_TARGET_MS    120U
#define BALL_LONG_SPEED_WINDOW_MIN_MS        95U
#define BALL_LONG_SPEED_WINDOW_MAX_MS       145U

#define TELEMETRY_PERIOD_MS                  100U
#define TELEMETRY_BUFFER_SIZE                160U
#define TELEMETRY_UART_IRQ_PRIORITY            4U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

Option_t Selected_Option;
Mode_t System_Mode;


uint8_t k230_rx_byte;//k230串口数据
uint8_t bule_rx_byte;//蓝牙串口数据
static volatile bool k230_uart_error = false;
static volatile bool stepmotor_uart_error = false;

volatile uint8_t stepmotor_position_request = 0U;
static float stepmotor_angle_degrees = 0.0f;
static bool stepmotor_link_ready = false;
static bool stepmotor_ready = false;
static bool stepmotor_stop_latched = false;
static StepWait_t stepmotor_wait = STEP_WAIT_NONE;
static uint32_t stepmotor_wait_started_ms = 0U;
static uint32_t stepmotor_last_query_ms = 0U;
static uint32_t stepmotor_last_command_ms = 0U;
static uint32_t stepmotor_last_position_rx_ms = 0U;
static uint32_t stepmotor_link_retry_delay_ms = STEP_DRIVER_BOOT_DELAY_MS;
static uint8_t stepmotor_position_timeout_count = 0U;
static bool stepmotor_enable_attempted = false;
static float stepmotor_sent_target_degrees = 0.0f;
static float stepmotor_accepted_target_degrees = 0.0f;
static char *stepmotor_status_text = "BOOT";

static bool ball_control_armed = false;
static BallTaskState_t ball_task_state = BALL_TASK_IDLE;
static float ball_target_cm = 0.0f;
static float ball_latest_raw_position_cm = 0.0f;
static float ball_filtered_position_cm = 0.0f;
static float ball_filtered_speed_cmps = 0.0f;
static float ball_filtered_long_speed_cmps = 0.0f;
static float ball_position_error_cm = 0.0f;
static float ball_hold_integral_degrees = 0.0f;
static float ball_motor_raw_degrees = 0.0f;
static float ball_motor_ramped_degrees = 0.0f;
static float ball_speed_history_position_cm[BALL_SPEED_HISTORY_SIZE];
static uint32_t ball_speed_history_timestamp_ms[BALL_SPEED_HISTORY_SIZE];
static uint8_t ball_speed_history_count = 0U;
static uint8_t ball_speed_history_next = 0U;
static bool ball_filter_ready = false;
static uint8_t ball_valid_streak = 0U;
static uint32_t ball_last_sequence = 0U;
static uint32_t ball_filter_timestamp_ms = 0U;
static uint32_t ball_last_control_ms = 0U;
static uint32_t ball_last_oled_ms = 0U;
static uint32_t ball_task_started_ms = 0U;
static uint32_t ball_task_window_started_ms = 0U;
static uint32_t ball_task_elapsed_ms = 0U;
static bool ball_task_overrun = false;
static uint32_t ball_status_hold_until_ms = 0U;
static bool ball_status_hold_active = false;
static char *ball_status_text = "SAFE";

static char telemetry_tx_buffer[TELEMETRY_BUFFER_SIZE];
static uint32_t telemetry_last_tx_ms = 0U;
static uint32_t telemetry_drop_count = 0U;

StepMotor_t step_motor;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static float ClampFloat(float value, float minimum, float maximum);
static float AbsFloat(float value);
static float RateLimitFloat(float current, float target, float maximum_step);
static void BallSpeedHistory_Reset(float position_cm, uint32_t timestamp_ms);
static uint8_t BallSpeedHistory_Update(
	float position_cm, uint32_t timestamp_ms,
	float *speed_cmps, float *long_speed_cmps);
static void BallControl_Disarm(char *reason);
static void BallStatus_SetTimed(char *message, uint32_t now_ms);
static bool BallStatus_IsHeld(uint32_t now_ms);
static char *BallControl_GetArmBlockReason(
	uint32_t now_ms, bool vision_fresh);
static void BallControl_ProcessMeasurement(
	const K230_BallMeasurement_t *measurement);
static void BallControl_Update(uint32_t now_ms, bool vision_fresh);
static void BallControl_UpdateOled(void);
static void StepMotor_EnterFault(char *reason);
static int32_t Telemetry_ScaleCenti(float value);
static uint8_t Telemetry_BuildFlags(bool vision_fresh);
static void Telemetry_Update(uint32_t now_ms, bool vision_fresh);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static float ClampFloat(float value, float minimum, float maximum)
{
	if (value < minimum) {
		return minimum;
	}
	if (value > maximum) {
		return maximum;
	}
	return value;
}

static float AbsFloat(float value)
{
	return (value < 0.0f) ? -value : value;
}

static float RateLimitFloat(float current, float target, float maximum_step)
{
	float delta = target - current;

	if (delta > maximum_step) {
		delta = maximum_step;
	} else if (delta < -maximum_step) {
		delta = -maximum_step;
	}
	return current + delta;
}

static void BallSpeedHistory_Reset(float position_cm, uint32_t timestamp_ms)
{
	ball_speed_history_position_cm[0] = position_cm;
	ball_speed_history_timestamp_ms[0] = timestamp_ms;
	ball_speed_history_count = 1U;
	ball_speed_history_next = 1U;
}

static uint8_t BallSpeedHistory_Update(
	float position_cm, uint32_t timestamp_ms,
	float *speed_cmps, float *long_speed_cmps)
{
	uint8_t index;
	uint8_t best_index = 0U;
	uint8_t long_best_index = 0U;
	uint32_t sample_timestamp_ms;
	uint32_t age_ms;
	uint32_t target_error_ms;
	uint32_t best_target_error_ms = 0xFFFFFFFFU;
	uint32_t long_best_target_error_ms = 0xFFFFFFFFU;
	uint32_t best_age_ms = 0U;
	uint32_t long_best_age_ms = 0U;
	bool found = false;
	bool long_found = false;
	uint8_t result_flags = 0U;

	for (index = 0U; index < ball_speed_history_count; ++index) {
		sample_timestamp_ms = ball_speed_history_timestamp_ms[index];
		if (timestamp_ms <= sample_timestamp_ms) {
			continue;
		}
		age_ms = timestamp_ms - sample_timestamp_ms;
		if ((age_ms >= BALL_SPEED_WINDOW_MIN_MS) &&
		    (age_ms <= BALL_SPEED_WINDOW_MAX_MS)) {
			target_error_ms =
				(age_ms > BALL_SPEED_WINDOW_TARGET_MS) ?
				(age_ms - BALL_SPEED_WINDOW_TARGET_MS) :
				(BALL_SPEED_WINDOW_TARGET_MS - age_ms);
			if (!found ||
			    (target_error_ms < best_target_error_ms)) {
				found = true;
				best_index = index;
				best_age_ms = age_ms;
				best_target_error_ms = target_error_ms;
			}
		}

		if ((age_ms >= BALL_LONG_SPEED_WINDOW_MIN_MS) &&
		    (age_ms <= BALL_LONG_SPEED_WINDOW_MAX_MS)) {
			target_error_ms =
				(age_ms > BALL_LONG_SPEED_WINDOW_TARGET_MS) ?
				(age_ms - BALL_LONG_SPEED_WINDOW_TARGET_MS) :
				(BALL_LONG_SPEED_WINDOW_TARGET_MS - age_ms);
			if (!long_found ||
			    (target_error_ms < long_best_target_error_ms)) {
				long_found = true;
				long_best_index = index;
				long_best_age_ms = age_ms;
				long_best_target_error_ms = target_error_ms;
			}
		}
	}

	if (found && (speed_cmps != NULL)) {
		*speed_cmps = ClampFloat(
			(position_cm -
			 ball_speed_history_position_cm[best_index]) *
				1000.0f / (float)best_age_ms,
			-BALL_FILTER_MAX_RAW_SPEED_CMPS,
			BALL_FILTER_MAX_RAW_SPEED_CMPS);
		result_flags |= 0x01U;
	}
	if (long_found && (long_speed_cmps != NULL)) {
		*long_speed_cmps = ClampFloat(
			(position_cm -
			 ball_speed_history_position_cm[long_best_index]) *
				1000.0f / (float)long_best_age_ms,
			-BALL_FILTER_MAX_LONG_SPEED_CMPS,
			BALL_FILTER_MAX_LONG_SPEED_CMPS);
		result_flags |= 0x02U;
	}

	ball_speed_history_position_cm[ball_speed_history_next] = position_cm;
	ball_speed_history_timestamp_ms[ball_speed_history_next] = timestamp_ms;
	++ball_speed_history_next;
	if (ball_speed_history_next >= BALL_SPEED_HISTORY_SIZE) {
		ball_speed_history_next = 0U;
	}
	if (ball_speed_history_count < BALL_SPEED_HISTORY_SIZE) {
		++ball_speed_history_count;
	}
	return result_flags;
}

static void BallStatus_SetTimed(char *message, uint32_t now_ms)
{
	ball_status_text = message;
	ball_status_hold_until_ms = now_ms + BALL_KEY_MESSAGE_HOLD_MS;
	ball_status_hold_active = true;
}

static bool BallStatus_IsHeld(uint32_t now_ms)
{
	if (!ball_status_hold_active) {
		return false;
	}
	if ((int32_t)(ball_status_hold_until_ms - now_ms) > 0) {
		return true;
	}
	ball_status_hold_active = false;
	return false;
}

static void BallControl_Disarm(char *reason)
{
	ball_control_armed = false;
	ball_task_state = BALL_TASK_IDLE;
	ball_target_cm = 0.0f;
	ball_position_error_cm = 0.0f;
	ball_hold_integral_degrees = 0.0f;
	ball_motor_raw_degrees = 0.0f;
	ball_task_window_started_ms = 0U;
	ball_task_elapsed_ms = 0U;
	ball_task_overrun = false;
	ball_status_hold_active = false;
	ball_status_text = reason;
}

static char *BallControl_GetArmBlockReason(
	uint32_t now_ms, bool vision_fresh)
{
	if (stepmotor_stop_latched) {
		return "NO:RESET";
	}
	if (!stepmotor_ready) {
		return "NO:MOTOR";
	}
	if (!vision_fresh ||
	    (ball_valid_streak < BALL_VALID_FRAMES_TO_ARM)) {
		return "NO:VISION";
	}
	if (AbsFloat(ball_filtered_position_cm) >
	    BALL_START_POSITION_LIMIT_CM) {
		return "NO:CENTER";
	}
	if (AbsFloat(ball_latest_raw_position_cm) >
	    BALL_START_RAW_LIMIT_CM) {
		return "NO:RAW";
	}
	if (AbsFloat(ball_filtered_speed_cmps) >
	    BALL_START_SPEED_LIMIT_CMPS) {
		return "NO:MOVING";
	}
	if ((now_ms - stepmotor_last_position_rx_ms) >
	    STEP_POSITION_FRESH_TIMEOUT_MS) {
		return "NO:POS";
	}
	if (AbsFloat(stepmotor_angle_degrees -
	             BALL_LEVEL_REPORTED_DEG) >
	    BALL_MOTOR_ARM_LIMIT_DEG) {
		return "NO:ANGLE";
	}
	if ((AbsFloat(stepmotor_accepted_target_degrees -
	              BALL_LEVEL_COMMAND_DEG) >
	     STEP_COMMAND_DEADBAND_DEG) ||
	    (AbsFloat(ball_motor_ramped_degrees -
	              BALL_LEVEL_COMMAND_DEG) >
	     STEP_COMMAND_DEADBAND_DEG)) {
		return "NO:LEVEL";
	}
	return NULL;
}

static void BallControl_ProcessMeasurement(
	const K230_BallMeasurement_t *measurement)
{
	float measured_cm;
	float raw_speed_cmps;
	float raw_long_speed_cmps;
	uint8_t speed_flags;

	if ((measurement == NULL) ||
		(measurement->sequence == ball_last_sequence)) {
		return;
	}

	ball_last_sequence = measurement->sequence;
	if (!measurement->valid) {
		ball_valid_streak = 0U;
		ball_filter_ready = false;
		ball_speed_history_count = 0U;
		ball_speed_history_next = 0U;
		ball_filtered_long_speed_cmps = 0.0f;
		ball_hold_integral_degrees = 0.0f;
		ball_task_window_started_ms = 0U;
		if (ball_control_armed) {
			ball_status_text = "VISION:WAIT";
		}
		return;
	}

	if (ball_valid_streak < 255U) {
		++ball_valid_streak;
	}
	measured_cm = (float)measurement->position_centicm / 100.0f;
	ball_latest_raw_position_cm = measured_cm;
	if (AbsFloat(measured_cm) >= BALL_EDGE_LIMIT_CM) {
		ball_valid_streak = 0U;
		BallControl_Disarm("BALL:EDGE");
	}

	if (!ball_filter_ready ||
		(measurement->timestamp_ms <= ball_filter_timestamp_ms) ||
		((measurement->timestamp_ms - ball_filter_timestamp_ms) >
		 K230_BALL_STALE_TIMEOUT_MS)) {
		ball_filtered_position_cm = measured_cm;
		ball_filtered_speed_cmps = 0.0f;
		ball_filtered_long_speed_cmps = 0.0f;
		ball_filter_timestamp_ms = measurement->timestamp_ms;
		BallSpeedHistory_Reset(
			measured_cm, measurement->timestamp_ms);
		ball_filter_ready = true;
		return;
	}

	ball_filtered_position_cm =
		ball_filtered_position_cm +
		BALL_POSITION_FILTER_ALPHA *
		(measured_cm - ball_filtered_position_cm);
	speed_flags = BallSpeedHistory_Update(
		measured_cm, measurement->timestamp_ms,
		&raw_speed_cmps, &raw_long_speed_cmps);
	if ((speed_flags & 0x01U) != 0U) {
		ball_filtered_speed_cmps =
			ball_filtered_speed_cmps +
			BALL_SPEED_FILTER_ALPHA *
			(raw_speed_cmps - ball_filtered_speed_cmps);
	}
	if ((speed_flags & 0x02U) != 0U) {
		ball_filtered_long_speed_cmps =
			ball_filtered_long_speed_cmps +
			BALL_LONG_SPEED_FILTER_ALPHA *
			(raw_long_speed_cmps - ball_filtered_long_speed_cmps);
	}
	ball_filter_timestamp_ms = measurement->timestamp_ms;
}

static void BallControl_Update(uint32_t now_ms, bool vision_fresh)
{
	float raw_degrees = BALL_LEVEL_COMMAND_DEG;
	float tilt_degrees = 0.0f;
	float position_error_cm = 0.0f;
	float distance_cm = 0.0f;
	float direction = 0.0f;
	float static_min_tilt_degrees = BALL_STATIC_MIN_POSITIVE_DEG;
	float maximum_velocity_cmps = 0.0f;
	float brake_acceleration_cmps2 = 0.0f;
	float stopping_distance_cm = 0.0f;
	float stopping_velocity_cmps = 0.0f;
	float reference_velocity_cmps = 0.0f;
	bool inside_window = false;
	float maximum_step =
		BALL_MOTOR_SLEW_DEG_PER_SECOND *
		((float)BALL_CONTROL_PERIOD_MS / 1000.0f);

	ball_position_error_cm = 0.0f;

	if (ball_control_armed) {
		if (!vision_fresh || !ball_filter_ready ||
		    (ball_valid_streak < BALL_VALID_FRAMES_TO_RESUME)) {
			ball_status_text = "VISION:WAIT";
			ball_hold_integral_degrees = 0.0f;
			ball_task_window_started_ms = 0U;
		} else if (AbsFloat(ball_filtered_position_cm) >=
		           BALL_EDGE_LIMIT_CM) {
			BallControl_Disarm("BALL:EDGE");
		} else {
			if (ball_task_state != BALL_TASK_HOLD_MINUS_5) {
				ball_task_elapsed_ms = now_ms - ball_task_started_ms;
				if (ball_task_elapsed_ms >= BALL_TASK_TIMEOUT_MS) {
					ball_task_overrun = true;
				}
			}

			position_error_cm =
				ball_target_cm - ball_filtered_position_cm;

			if (ball_task_state == BALL_TASK_TO_PLUS_5) {
				inside_window =
					(AbsFloat(position_error_cm) <=
					 BALL_TASK_PLUS_WINDOW_CM) &&
					(AbsFloat(ball_filtered_speed_cmps) <=
					 BALL_TASK_PLUS_SPEED_CMPS);
				if (inside_window) {
					if (ball_task_window_started_ms == 0U) {
						ball_task_window_started_ms = now_ms;
					} else if ((now_ms - ball_task_window_started_ms) >=
					           BALL_TASK_PLUS_SETTLE_MS) {
						ball_task_state = BALL_TASK_TO_MINUS_5;
						ball_target_cm = -BALL_TASK_TARGET_CM;
						ball_task_window_started_ms = 0U;
						ball_hold_integral_degrees = 0.0f;
						position_error_cm =
							ball_target_cm - ball_filtered_position_cm;
					}
				} else {
					ball_task_window_started_ms = 0U;
				}
			} else if (ball_task_state == BALL_TASK_TO_MINUS_5) {
				inside_window =
					(AbsFloat(position_error_cm) <=
					 BALL_TASK_FINAL_WINDOW_CM) &&
					(AbsFloat(ball_filtered_long_speed_cmps) <=
					 BALL_TASK_FINAL_LONG_SPEED_CMPS);
				if (inside_window) {
					if (ball_task_window_started_ms == 0U) {
						ball_task_window_started_ms = now_ms;
					} else if ((now_ms - ball_task_window_started_ms) >=
					           BALL_TASK_FINAL_SETTLE_MS) {
						ball_task_state = BALL_TASK_HOLD_MINUS_5;
						ball_task_window_started_ms = 0U;
					}
				} else {
					ball_task_window_started_ms = 0U;
				}
			}

			ball_position_error_cm = position_error_cm;
			if (position_error_cm > 0.0f) {
				direction = 1.0f;
			} else if (position_error_cm < 0.0f) {
				direction = -1.0f;
				static_min_tilt_degrees = BALL_STATIC_MIN_NEGATIVE_DEG;
			}
			distance_cm = AbsFloat(position_error_cm);

			if (ball_task_state == BALL_TASK_HOLD_MINUS_5) {
				ball_status_text = "DONE:-5";
				if ((distance_cm <= BALL_HOLD_DEADBAND_CM) &&
				    (AbsFloat(ball_filtered_long_speed_cmps) <=
				     BALL_HOLD_LONG_SPEED_CMPS)) {
					tilt_degrees = 0.0f;
					ball_hold_integral_degrees *= 0.90f;
				} else {
					ball_hold_integral_degrees +=
						BALL_HOLD_INTEGRAL_GAIN * position_error_cm *
						((float)BALL_CONTROL_PERIOD_MS / 1000.0f);
					ball_hold_integral_degrees = ClampFloat(
						ball_hold_integral_degrees,
						-BALL_HOLD_INTEGRAL_LIMIT_DEG,
						BALL_HOLD_INTEGRAL_LIMIT_DEG);
					tilt_degrees =
						BALL_TERMINAL_KP_DEG_PER_CM * position_error_cm -
						BALL_TERMINAL_KD_DEG_PER_CMPS *
						ball_filtered_speed_cmps +
						ball_hold_integral_degrees;
					if ((distance_cm > 0.65f) &&
					    (AbsFloat(ball_filtered_speed_cmps) < 0.55f) &&
					    (AbsFloat(tilt_degrees) <
					     static_min_tilt_degrees)) {
						tilt_degrees =
							direction * static_min_tilt_degrees;
					}
				}
			} else if (distance_cm <= BALL_TERMINAL_DISTANCE_CM) {
				ball_status_text =
					(ball_task_state == BALL_TASK_TO_PLUS_5) ?
					(ball_task_overrun ? "LATE:+5" : "CAP:+5") :
					(ball_task_overrun ? "LATE:-5" : "CAP:-5");
				if ((ball_task_state != BALL_TASK_TO_PLUS_5) &&
				    (AbsFloat(ball_filtered_speed_cmps) <= 2.0f)) {
					ball_hold_integral_degrees +=
						BALL_HOLD_INTEGRAL_GAIN * position_error_cm *
						((float)BALL_CONTROL_PERIOD_MS / 1000.0f);
					ball_hold_integral_degrees = ClampFloat(
						ball_hold_integral_degrees,
						-BALL_HOLD_INTEGRAL_LIMIT_DEG,
						BALL_HOLD_INTEGRAL_LIMIT_DEG);
				} else {
					ball_hold_integral_degrees *= 0.92f;
				}
				tilt_degrees =
					BALL_TERMINAL_KP_DEG_PER_CM * position_error_cm -
					BALL_TERMINAL_KD_DEG_PER_CMPS *
					ball_filtered_speed_cmps +
					ball_hold_integral_degrees;
				if ((distance_cm > 0.65f) &&
				    (AbsFloat(ball_filtered_speed_cmps) < 0.50f) &&
				    (AbsFloat(tilt_degrees) < static_min_tilt_degrees)) {
					tilt_degrees = direction * static_min_tilt_degrees;
				}
				tilt_degrees = ClampFloat(
					tilt_degrees,
					-BALL_TERMINAL_LIMIT_DEG,
					BALL_TERMINAL_LIMIT_DEG);
			} else {
				ball_status_text =
					(ball_task_state == BALL_TASK_TO_PLUS_5) ?
					(ball_task_overrun ? "LATE:+5" : "RUN:+5") :
					(ball_task_overrun ? "LATE:-5" : "RUN:-5");
				if ((ball_task_state == BALL_TASK_TO_PLUS_5) ||
				    (distance_cm > 2.5f)) {
					ball_hold_integral_degrees *= 0.92f;
				}
				if (ball_task_state == BALL_TASK_TO_PLUS_5) {
					maximum_velocity_cmps = BALL_PROFILE_VMAX_PLUS_CMPS;
					brake_acceleration_cmps2 =
						BALL_PROFILE_BRAKE_PLUS_CMPS2;
				} else {
					maximum_velocity_cmps = BALL_PROFILE_VMAX_MINUS_CMPS;
					brake_acceleration_cmps2 =
						BALL_PROFILE_BRAKE_MINUS_CMPS2;
				}
				stopping_distance_cm =
					distance_cm - BALL_PROFILE_STOP_MARGIN_CM;
				if (stopping_distance_cm < 0.0f) {
					stopping_distance_cm = 0.0f;
				}
				stopping_velocity_cmps = sqrtf(
					2.0f * brake_acceleration_cmps2 *
					stopping_distance_cm);
				reference_velocity_cmps = direction * ClampFloat(
					stopping_velocity_cmps, 0.0f, maximum_velocity_cmps);
				tilt_degrees =
					BALL_PROFILE_KV_DEG_PER_CMPS *
					(reference_velocity_cmps - ball_filtered_speed_cmps) +
					BALL_PROFILE_KP_DEG_PER_CM * position_error_cm +
					direction * BALL_PROFILE_FRICTION_FF_DEG +
					ball_hold_integral_degrees;
				if ((distance_cm > BALL_STATIC_ERROR_CM) &&
				    (AbsFloat(ball_filtered_speed_cmps) <
				     BALL_STATIC_SPEED_CMPS) &&
				    (AbsFloat(tilt_degrees) < static_min_tilt_degrees)) {
					tilt_degrees = direction * static_min_tilt_degrees;
				}
				tilt_degrees = ClampFloat(
					tilt_degrees,
					-BALL_PROFILE_RELATIVE_LIMIT_DEG,
					BALL_PROFILE_RELATIVE_LIMIT_DEG);
			}

			tilt_degrees *= BALL_MOTOR_FROM_CONTROL_SIGN;
			raw_degrees =
				BALL_LEVEL_COMMAND_DEG + tilt_degrees;
			raw_degrees = ClampFloat(raw_degrees,
			                         -BALL_MOTOR_LIMIT_DEG,
			                         BALL_MOTOR_LIMIT_DEG);
		}
	}

	ball_motor_raw_degrees = raw_degrees;
	ball_motor_ramped_degrees = RateLimitFloat(
		ball_motor_ramped_degrees, ball_motor_raw_degrees, maximum_step);
	ball_motor_ramped_degrees = ClampFloat(
		ball_motor_ramped_degrees,
		-BALL_MOTOR_LIMIT_DEG,
		BALL_MOTOR_LIMIT_DEG);
	ball_last_control_ms = now_ms;
}

static void BallControl_UpdateOled(void)
{
	OLED_ClearArea(0, 0, 128, 64);

	OLED_ShowString(0, 0, "X:", OLED_8X16);
	OLED_ShowFloatNum(16, 0, ball_filtered_position_cm, 2, 2, OLED_8X16);
	OLED_ShowString(72, 0, "T:", OLED_8X16);
	OLED_ShowFloatNum(88, 0, ball_target_cm, 1, 1, OLED_8X16);

	OLED_ShowString(0, 16, "V:", OLED_8X16);
	OLED_ShowFloatNum(16, 16, ball_filtered_speed_cmps, 2, 1, OLED_8X16);
	OLED_ShowString(72, 16, "E:", OLED_8X16);
	OLED_ShowFloatNum(88, 16, ball_position_error_cm, 2, 1, OLED_8X16);

	OLED_ShowString(0, 32, ball_status_text, OLED_8X16);
	OLED_ShowString(72, 32, stepmotor_status_text, OLED_8X16);

	OLED_ShowString(0, 48, "I:", OLED_8X16);
	OLED_ShowFloatNum(
		16, 48, ball_hold_integral_degrees, 2, 1, OLED_8X16);
	OLED_ShowString(72, 48, "U:", OLED_8X16);
	OLED_ShowFloatNum(88, 48, ball_motor_ramped_degrees, 2, 1, OLED_8X16);
	OLED_Update();
}

static void StepMotor_EnterFault(char *reason)
{
	BallControl_Disarm(reason);
	stepmotor_ready = false;
	stepmotor_stop_latched = true;
	stepmotor_wait = STEP_WAIT_NONE;
	(void)StepMotor_StopNow(&step_motor);
	stepmotor_status_text = "FAULT";
}

static int32_t Telemetry_ScaleCenti(float value)
{
	float scaled = value * 100.0f;

	if (scaled >= 0.0f) {
		scaled += 0.5f;
	} else {
		scaled -= 0.5f;
	}
	return (int32_t)scaled;
}

static uint8_t Telemetry_BuildFlags(bool vision_fresh)
{
	uint8_t flags = 0U;

	if (vision_fresh) {
		flags |= 0x01U;
	}
	if (ball_filter_ready) {
		flags |= 0x02U;
	}
	if (ball_control_armed) {
		flags |= 0x04U;
	}
	if (stepmotor_link_ready) {
		flags |= 0x08U;
	}
	if (stepmotor_ready) {
		flags |= 0x10U;
	}
	if (stepmotor_stop_latched) {
		flags |= 0x20U;
	}
	if (k230_uart_error) {
		flags |= 0x40U;
	}
	if (stepmotor_uart_error) {
		flags |= 0x80U;
	}
	return flags;
}

static void Telemetry_Update(uint32_t now_ms, bool vision_fresh)
{
	int frame_length;
	uint8_t flags;

	if ((now_ms - telemetry_last_tx_ms) < TELEMETRY_PERIOD_MS) {
		return;
	}
	if (HAL_UART_GetState(&huart4) != HAL_UART_STATE_READY) {
		return;
	}

	flags = Telemetry_BuildFlags(vision_fresh);
	frame_length = snprintf(
		telemetry_tx_buffer,
		sizeof(telemetry_tx_buffer),
		"$T,H11,%lu,%lu,%02X,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%s,%s#\r\n",
		(unsigned long)now_ms,
		(unsigned long)ball_last_sequence,
		(unsigned int)flags,
		(long)Telemetry_ScaleCenti(ball_filtered_position_cm),
		(long)Telemetry_ScaleCenti(ball_latest_raw_position_cm),
		(long)Telemetry_ScaleCenti(ball_filtered_speed_cmps),
		(long)Telemetry_ScaleCenti(ball_filtered_long_speed_cmps),
		(long)Telemetry_ScaleCenti(ball_position_error_cm),
		(long)Telemetry_ScaleCenti(ball_hold_integral_degrees),
		(long)Telemetry_ScaleCenti(ball_motor_ramped_degrees),
		(long)Telemetry_ScaleCenti(stepmotor_angle_degrees),
		(unsigned long)telemetry_drop_count,
		ball_status_text,
		stepmotor_status_text);
	if ((frame_length <= 0) ||
	    (frame_length >= (int)sizeof(telemetry_tx_buffer))) {
		++telemetry_drop_count;
		telemetry_last_tx_ms = now_ms;
		return;
	}

	if (HAL_UART_Transmit_IT(
			&huart4,
			(uint8_t *)telemetry_tx_buffer,
			(uint16_t)frame_length) == HAL_OK) {
		telemetry_last_tx_ms = now_ms;
	} else {
		++telemetry_drop_count;
	}
}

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
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM2_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */

	HAL_NVIC_SetPriority(
		UART4_IRQn, TELEMETRY_UART_IRQ_PRIORITY, 0U);
	HAL_NVIC_EnableIRQ(UART4_IRQn);

	OLED_Init();
	Key_Init();
	
		//定时器中断开启
	HAL_TIM_Base_Start_IT(&htim2);

	// --- 3. 重新开启 PWM ---
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);

	// --- 4. 强制开启主输出 (MOE) ---
	// 即使 CubeMX 配置了自动开启，这里手动再开一次
	__HAL_TIM_MOE_ENABLE(&htim8);
	
	BuleSerial_StartRx();       //启动接收蓝牙数据                     
	K230_ProtocolReset();
	HAL_UART_Receive_IT(&huart5, &k230_rx_byte, 1);
  
	
	StepMotor_Init(&step_motor, &huart3, STEP_MOTOR_DEFAULT_ADDRESS,
	               STEP_MOTOR_DEFAULT_PULSES_PER_REV);
	(void)StepMotor_StartReceive(&step_motor);

	stepmotor_last_query_ms = HAL_GetTick();
	ball_last_control_ms = HAL_GetTick();
	ball_last_oled_ms = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
	
  /* USER CODE BEGIN WHILE */
		
  while (1)
  {
		{
			uint8_t response[STEP_MOTOR_RX_FRAME_MAX_LENGTH];
			uint8_t response_length;
			uint8_t key_value;
			int32_t position_units;
			uint32_t now_ms = HAL_GetTick();
			bool vision_fresh;
			char *arm_block_reason;
			K230_BallMeasurement_t ball_measurement;

			(void)K230_GetBallMeasurement(&ball_measurement);
			BallControl_ProcessMeasurement(&ball_measurement);
			vision_fresh =
				ball_measurement.valid &&
				((now_ms - ball_measurement.timestamp_ms) <=
				 K230_BALL_STALE_TIMEOUT_MS);
			if (!vision_fresh) {
				ball_valid_streak = 0U;
			}

			if (k230_uart_error) {
				BallControl_Disarm("UART5:ERR");
				ball_valid_streak = 0U;
				ball_filter_ready = false;
				K230_ProtocolReset();
				(void)HAL_UART_AbortReceive(&huart5);
				k230_uart_error =
					(HAL_UART_Receive_IT(
						&huart5, &k230_rx_byte, 1U) != HAL_OK);
			}
			if (stepmotor_uart_error) {
				stepmotor_uart_error = false;
				StepMotor_EnterFault("UART3:ERR");
			}

			/* K3 is an immediate, latched emergency stop. */
			if (!stepmotor_stop_latched &&
				(HAL_GPIO_ReadPin(Key3_GPIO_Port, Key3_Pin) ==
				 GPIO_PIN_RESET)) {
				BallControl_Disarm("ESTOP");
				(void)StepMotor_StopNow(&step_motor);
				stepmotor_position_request = 0U;
				stepmotor_stop_latched = true;
				stepmotor_wait = STEP_WAIT_NONE;
				stepmotor_status_text = "STOP";
			}

			key_value = Key_GetNum();
			if (key_value == 1U) {
				if (!ball_control_armed) {
					arm_block_reason =
						BallControl_GetArmBlockReason(
							now_ms, vision_fresh);
					if (arm_block_reason != NULL) {
						BallStatus_SetTimed(
							arm_block_reason, now_ms);
					} else {
						ball_control_armed = true;
						ball_task_state = BALL_TASK_TO_PLUS_5;
						ball_target_cm = BALL_TASK_TARGET_CM;
						ball_hold_integral_degrees = 0.0f;
						ball_task_started_ms = now_ms;
						ball_task_window_started_ms = 0U;
						ball_task_elapsed_ms = 0U;
						ball_task_overrun = false;
						ball_status_hold_active = false;
						ball_status_text = "RUN:+5";
					}
				}
			} else if (key_value == 2U) {
				if (stepmotor_stop_latched) {
					BallStatus_SetTimed("NO:RESET", now_ms);
				} else {
					BallControl_Disarm("SAFE");
					BallStatus_SetTimed("CANCEL", now_ms);
				}
			}

			if (!ball_control_armed &&
			    !BallStatus_IsHeld(now_ms) &&
			    !stepmotor_stop_latched) {
				arm_block_reason =
					BallControl_GetArmBlockReason(
						now_ms, vision_fresh);
				ball_status_text =
					(arm_block_reason == NULL) ?
					"K1:READY" : arm_block_reason;
			}

			if ((now_ms - ball_last_control_ms) >=
			    BALL_CONTROL_PERIOD_MS) {
				BallControl_Update(now_ms, vision_fresh);
			}

			if (StepMotor_TakeResponse(&step_motor, response, &response_length)) {
				if ((stepmotor_wait == STEP_WAIT_POSITION) &&
					StepMotor_ParseActualPosition(
						&step_motor, response, response_length,
						&position_units)) {
					stepmotor_angle_degrees =
						StepMotor_PositionUnitsToDegrees(position_units);
					stepmotor_wait = STEP_WAIT_NONE;
					stepmotor_position_timeout_count = 0U;
					stepmotor_last_position_rx_ms = now_ms;
					if (!stepmotor_link_ready) {
						/*
						 * Synchronize the retained Emm absolute position
						 * with the command convention before normal target
						 * deadband handling. Emm position feedback has the
						 * opposite sign to H10 absolute commands.
						 */
						stepmotor_accepted_target_degrees =
							-stepmotor_angle_degrees;
						ball_motor_raw_degrees =
							stepmotor_accepted_target_degrees;
						ball_motor_ramped_degrees =
							stepmotor_accepted_target_degrees;
						stepmotor_link_ready = true;
						stepmotor_status_text = "LINK";
					} else {
						stepmotor_status_text = "POS:OK";
					}
					if (AbsFloat(stepmotor_angle_degrees) >
					    BALL_MOTOR_FAULT_LIMIT_DEG) {
						StepMotor_EnterFault("MTR:ANG");
					}
				} else if ((response_length == 4U) &&
					(response[1] == STEP_MOTOR_COMMAND_ENABLE) &&
					(stepmotor_wait == STEP_WAIT_ENABLE)) {
					StepMotor_Response_t enable_response =
						StepMotor_ParseControlResponse(
							&step_motor, response, response_length,
							STEP_MOTOR_COMMAND_ENABLE);

					stepmotor_wait = STEP_WAIT_NONE;
					if (enable_response == STEP_MOTOR_RESPONSE_ACK) {
						stepmotor_ready = true;
						stepmotor_status_text = "READY";
					} else {
						StepMotor_EnterFault("EN:ERR");
					}
				} else if ((response_length == 4U) &&
					(response[1] == STEP_MOTOR_COMMAND_POSITION) &&
					(stepmotor_wait == STEP_WAIT_MOVE)) {
					StepMotor_Response_t move_response =
						StepMotor_ParseControlResponse(
							&step_motor, response, response_length,
							STEP_MOTOR_COMMAND_POSITION);

					if ((move_response == STEP_MOTOR_RESPONSE_ACK) ||
						(move_response == STEP_MOTOR_RESPONSE_REACHED)) {
						stepmotor_accepted_target_degrees =
							stepmotor_sent_target_degrees;
						stepmotor_wait = STEP_WAIT_NONE;
						stepmotor_status_text = "MOVE:OK";
					} else {
						StepMotor_EnterFault("MOV:ERR");
					}
				}
			}

			if ((stepmotor_wait != STEP_WAIT_NONE) &&
				((now_ms - stepmotor_wait_started_ms) >=
				 ((stepmotor_wait == STEP_WAIT_MOVE) ?
				  STEP_MOVE_RESPONSE_TIMEOUT_MS :
				  STEP_RESPONSE_TIMEOUT_MS))) {
				StepWait_t timed_out_wait = stepmotor_wait;
				stepmotor_wait = STEP_WAIT_NONE;
				if (timed_out_wait == STEP_WAIT_MOVE) {
					/*
					 * Emm may report position completion instead of an
					 * immediate ACK.  A large target change can exceed
					 * 100 ms at 30 rpm, so one missing FD reply is not
					 * enough to latch a fault.  Treat the command as sent
					 * and verify the link with an actual-position query.
					 */
					stepmotor_accepted_target_degrees =
						stepmotor_sent_target_degrees;
					stepmotor_position_request = 1U;
					stepmotor_status_text = "MOV:MISS";
				} else if (timed_out_wait == STEP_WAIT_ENABLE) {
					StepMotor_EnterFault("EN:TO");
				} else {
					if (stepmotor_position_timeout_count < 255U) {
						++stepmotor_position_timeout_count;
					}
					stepmotor_status_text = "POS:TO";
					if (stepmotor_link_ready &&
						(stepmotor_position_timeout_count >= 3U)) {
						StepMotor_EnterFault("MTR:LOST");
					}
					stepmotor_link_retry_delay_ms =
						STEP_LINK_RETRY_DELAY_MS;
				}
			}

			if (!stepmotor_stop_latched &&
				(stepmotor_wait == STEP_WAIT_NONE) &&
				!step_motor.response_ready &&
				!stepmotor_link_ready &&
				((now_ms - stepmotor_last_query_ms) >=
				 stepmotor_link_retry_delay_ms)) {
				if (StepMotor_RequestActualPosition(&step_motor) == HAL_OK) {
					stepmotor_wait = STEP_WAIT_POSITION;
					stepmotor_wait_started_ms = now_ms;
					stepmotor_last_query_ms = now_ms;
					stepmotor_status_text = "TX:36";
				}
			} else if (!stepmotor_stop_latched &&
				stepmotor_link_ready &&
				!stepmotor_enable_attempted &&
				(stepmotor_wait == STEP_WAIT_NONE) &&
				!step_motor.response_ready) {
				stepmotor_enable_attempted = true;
				if (StepMotor_Enable(&step_motor, true) == HAL_OK) {
					stepmotor_wait = STEP_WAIT_ENABLE;
					stepmotor_wait_started_ms = now_ms;
					stepmotor_status_text = "TX:F3";
				} else {
					StepMotor_EnterFault("EN:TX");
				}
			} else if (!stepmotor_stop_latched &&
				stepmotor_ready &&
				(stepmotor_wait == STEP_WAIT_NONE) &&
				!step_motor.response_ready &&
				!stepmotor_position_request &&
				((now_ms - stepmotor_last_query_ms) <
				 STEP_POSITION_QUERY_PERIOD_MS) &&
				((now_ms - stepmotor_last_command_ms) >=
				 STEP_COMMAND_PERIOD_MS) &&
				(AbsFloat(ball_motor_ramped_degrees -
				          stepmotor_accepted_target_degrees) >=
				 STEP_COMMAND_DEADBAND_DEG)) {
				stepmotor_sent_target_degrees =
					ClampFloat(ball_motor_ramped_degrees,
					           -BALL_MOTOR_LIMIT_DEG,
					           BALL_MOTOR_LIMIT_DEG);
				if (StepMotor_MoveAbsoluteDegrees(
						&step_motor,
						stepmotor_sent_target_degrees,
						STEP_SPEED_RPM,
						STEP_ACCELERATION) == HAL_OK) {
					stepmotor_wait = STEP_WAIT_MOVE;
					stepmotor_wait_started_ms = now_ms;
					stepmotor_last_command_ms = now_ms;
					stepmotor_status_text = "TX:FD";
				} else {
					StepMotor_EnterFault("MOV:TX");
				}
			} else if (!stepmotor_stop_latched &&
				stepmotor_ready &&
				(stepmotor_wait == STEP_WAIT_NONE) &&
				!step_motor.response_ready &&
				(stepmotor_position_request ||
				 ((now_ms - stepmotor_last_query_ms) >=
				  STEP_POSITION_QUERY_PERIOD_MS))) {
				stepmotor_position_request = 0U;
				if (StepMotor_RequestActualPosition(&step_motor) == HAL_OK) {
					stepmotor_wait = STEP_WAIT_POSITION;
					stepmotor_wait_started_ms = now_ms;
					stepmotor_last_query_ms = now_ms;
				}
			}

			if ((now_ms - ball_last_oled_ms) >= BALL_OLED_PERIOD_MS) {
				BallControl_UpdateOled();
				ball_last_oled_ms = now_ms;
			}
			Telemetry_Update(now_ms, vision_fresh);
		}
		
		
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

//定时器2的回调函数
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance==TIM2)
    {
		static uint8_t stepmotor_position_tick = 0U;

			Key_Tick();
			Encoder_Tick();
			if (++stepmotor_position_tick >= 100U) {
				stepmotor_position_tick = 0U;
				stepmotor_position_request = 1U;
			}
		}

}
		
//统一串口中断接受

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == UART5) {      // K230
        K230_RxHandler(k230_rx_byte);
        HAL_UART_Receive_IT(&huart5, &k230_rx_byte, 1);
    }
    else if(huart->Instance == USART2) { // 蓝牙
        BlueSerial_RxHandler(bule_rx_byte);
        HAL_UART_Receive_IT(&huart2, &bule_rx_byte, 1);
		}
	else if (huart->Instance == USART3) {
		StepMotor_OnRxComplete(&step_motor);
	}

}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == UART5) {
		k230_uart_error = true;
	} else if (huart->Instance == USART3) {
		stepmotor_uart_error = true;
	} else if (huart->Instance == USART2) {
		__HAL_UART_CLEAR_PEFLAG(huart);
		__HAL_UART_CLEAR_FEFLAG(huart);
		__HAL_UART_CLEAR_NEFLAG(huart);
		__HAL_UART_CLEAR_OREFLAG(huart);
		__HAL_UART_CLEAR_IDLEFLAG(huart);
		BuleSerial_StartRx();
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
#ifdef USE_FULL_ASSERT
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
