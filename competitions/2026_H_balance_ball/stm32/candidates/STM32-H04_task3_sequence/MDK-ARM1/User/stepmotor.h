#ifndef STEPMOTOR_H
#define STEPMOTOR_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* Emm V5.0 default UART protocol settings. */
#define STEP_MOTOR_DEFAULT_ADDRESS             1U
#define STEP_MOTOR_DEFAULT_PULSES_PER_REV       3200U
#define STEP_MOTOR_DEFAULT_TX_TIMEOUT_MS        20U
#define STEP_MOTOR_FIXED_CHECKSUM               0x6BU
#define STEP_MOTOR_ENCODER_UNITS_PER_REV        65536L
#define STEP_MOTOR_RX_FRAME_MAX_LENGTH           8U
#define STEP_MOTOR_COMMAND_ENABLE               0xF3U
#define STEP_MOTOR_COMMAND_POSITION             0xFDU

#define STEP_MOTOR_MOTION_RELATIVE_TARGET        0U
#define STEP_MOTOR_MOTION_ABSOLUTE               1U
#define STEP_MOTOR_MOTION_RELATIVE_CURRENT       2U

typedef enum
{
    STEP_MOTOR_DIR_CW = 0U,
    STEP_MOTOR_DIR_CCW = 1U
} StepMotor_Direction_t;

typedef enum
{
    STEP_MOTOR_CHECKSUM_FIXED_6B = 0U,
    STEP_MOTOR_CHECKSUM_XOR
} StepMotor_Checksum_t;

typedef struct
{
    UART_HandleTypeDef *uart;
    uint8_t address;
    uint32_t pulses_per_revolution;
    uint32_t tx_timeout_ms;
    StepMotor_Checksum_t checksum;
    uint8_t rx_byte;
    uint8_t rx_frame[STEP_MOTOR_RX_FRAME_MAX_LENGTH];
    uint8_t rx_length;
    uint8_t rx_expected_length;
    volatile bool response_ready;
} StepMotor_t;

typedef enum
{
    STEP_MOTOR_RESPONSE_INVALID = 0U,
    STEP_MOTOR_RESPONSE_ACK,
    STEP_MOTOR_RESPONSE_REACHED,
    STEP_MOTOR_RESPONSE_REJECTED,
    STEP_MOTOR_RESPONSE_ERROR
} StepMotor_Response_t;

void StepMotor_Init(StepMotor_t *motor, UART_HandleTypeDef *uart,
                    uint8_t address, uint32_t pulses_per_revolution);
void StepMotor_SetChecksum(StepMotor_t *motor, StepMotor_Checksum_t checksum);
HAL_StatusTypeDef StepMotor_StartReceive(StepMotor_t *motor);
void StepMotor_OnRxComplete(StepMotor_t *motor);
bool StepMotor_TakeResponse(StepMotor_t *motor, uint8_t *frame,
                            uint8_t *length);

HAL_StatusTypeDef StepMotor_Enable(const StepMotor_t *motor, bool enable);
HAL_StatusTypeDef StepMotor_StopNow(const StepMotor_t *motor);
HAL_StatusTypeDef StepMotor_ResetCurrentPosition(const StepMotor_t *motor);
HAL_StatusTypeDef StepMotor_RequestActualPosition(const StepMotor_t *motor);

HAL_StatusTypeDef StepMotor_MoveRelativePulses(const StepMotor_t *motor,
                                                StepMotor_Direction_t direction,
                                                uint16_t speed_rpm,
                                                uint8_t acceleration,
                                                uint32_t pulses);
HAL_StatusTypeDef StepMotor_MoveAbsolutePulses(const StepMotor_t *motor,
                                                StepMotor_Direction_t direction,
                                                uint16_t speed_rpm,
                                                uint8_t acceleration,
                                                uint32_t pulses);
HAL_StatusTypeDef StepMotor_MoveRelativeDegrees(const StepMotor_t *motor,
                                                 float motor_degrees,
                                                 uint16_t speed_rpm,
                                                 uint8_t acceleration);
HAL_StatusTypeDef StepMotor_MoveAbsoluteDegrees(const StepMotor_t *motor,
                                                 float motor_degrees,
                                                 uint16_t speed_rpm,
                                                 uint8_t acceleration);

StepMotor_Response_t StepMotor_ParseControlResponse(const StepMotor_t *motor,
                                                     const uint8_t *frame,
                                                     uint16_t length,
                                                     uint8_t expected_function);
bool StepMotor_ParseActualPosition(const StepMotor_t *motor, const uint8_t *frame,
                                   uint16_t length, int32_t *position_units);
float StepMotor_PositionUnitsToDegrees(int32_t position_units);

#endif /* STEPMOTOR_H */
