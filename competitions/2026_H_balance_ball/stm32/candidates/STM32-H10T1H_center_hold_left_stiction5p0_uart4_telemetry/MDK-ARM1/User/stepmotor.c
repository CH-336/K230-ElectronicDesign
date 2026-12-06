#include "stepmotor.h"

#include <stddef.h>

#define STEP_MOTOR_FUNC_RESET_POSITION  0x0AU
#define STEP_MOTOR_FUNC_READ_POSITION   0x36U
#define STEP_MOTOR_FUNC_ENABLE           0xF3U
#define STEP_MOTOR_FUNC_POSITION          0xFDU
#define STEP_MOTOR_FUNC_STOP              0xFEU

#define STEP_MOTOR_ENABLE_MAGIC           0xABU
#define STEP_MOTOR_RESET_POSITION_MAGIC   0x6DU
#define STEP_MOTOR_STOP_MAGIC             0x98U

#define STEP_MOTOR_ACK_STATUS             0x02U
#define STEP_MOTOR_REJECT_STATUS          0xE2U
#define STEP_MOTOR_ERROR_FUNCTION         0x00U
#define STEP_MOTOR_ERROR_STATUS           0xEEU

static uint8_t StepMotor_CalculateChecksum(const StepMotor_t *motor,
                                           const uint8_t *data, uint16_t length)
{
    uint16_t index;
    uint8_t checksum = 0U;

    if (motor->checksum == STEP_MOTOR_CHECKSUM_FIXED_6B) {
        return STEP_MOTOR_FIXED_CHECKSUM;
    }

    for (index = 0U; index < length; ++index) {
        checksum ^= data[index];
    }

    return checksum;
}

static void StepMotor_ResetRxFrame(StepMotor_t *motor)
{
    motor->rx_length = 0U;
    motor->rx_expected_length = 0U;
}

static bool StepMotor_IsValid(const StepMotor_t *motor)
{
    return (motor != NULL) && (motor->uart != NULL) &&
           (motor->address != 0U) && (motor->pulses_per_revolution != 0U);
}

static HAL_StatusTypeDef StepMotor_Send(const StepMotor_t *motor,
                                        uint8_t *frame, uint16_t length)
{
    if ((!StepMotor_IsValid(motor)) || (frame == NULL) || (length < 2U)) {
        return HAL_ERROR;
    }

    frame[length - 1U] = StepMotor_CalculateChecksum(motor, frame, length - 1U);
    return HAL_UART_Transmit(motor->uart, frame, length, motor->tx_timeout_ms);
}

static HAL_StatusTypeDef StepMotor_MovePulses(const StepMotor_t *motor,
                                              StepMotor_Direction_t direction,
                                              uint16_t speed_rpm,
                                              uint8_t acceleration,
                                              uint32_t pulses,
                                              uint8_t motion_mode)
{
    uint8_t frame[13];

    if ((!StepMotor_IsValid(motor)) || (speed_rpm == 0U) ||
        (motion_mode > STEP_MOTOR_MOTION_RELATIVE_CURRENT)) {
        return HAL_ERROR;
    }

    if ((pulses == 0U) &&
        (motion_mode != STEP_MOTOR_MOTION_ABSOLUTE)) {
        return HAL_OK;
    }

    frame[0] = motor->address;
    frame[1] = STEP_MOTOR_FUNC_POSITION;
    frame[2] = (uint8_t)direction;
    frame[3] = (uint8_t)(speed_rpm >> 8U);
    frame[4] = (uint8_t)speed_rpm;
    frame[5] = acceleration;
    frame[6] = (uint8_t)(pulses >> 24U);
    frame[7] = (uint8_t)(pulses >> 16U);
    frame[8] = (uint8_t)(pulses >> 8U);
    frame[9] = (uint8_t)pulses;
    frame[10] = motion_mode;
    frame[11] = 0U; /* No multi-axis synchronization. */
    frame[12] = 0U;

    return StepMotor_Send(motor, frame, sizeof(frame));
}

static uint32_t StepMotor_DegreesToPulses(const StepMotor_t *motor, float degrees)
{
    float magnitude = degrees;
    float pulses;

    if (magnitude < 0.0f) {
        magnitude = -magnitude;
    }

    pulses = magnitude * (float)motor->pulses_per_revolution / 360.0f;
    if ((pulses > 0.0f) && (pulses < 1.0f)) {
        return 1U;
    }

    return (uint32_t)(pulses + 0.5f);
}

void StepMotor_Init(StepMotor_t *motor, UART_HandleTypeDef *uart,
                    uint8_t address, uint32_t pulses_per_revolution)
{
    if (motor == NULL) {
        return;
    }

    motor->uart = uart;
    motor->address = address;
    motor->pulses_per_revolution = pulses_per_revolution;
    motor->tx_timeout_ms = STEP_MOTOR_DEFAULT_TX_TIMEOUT_MS;
    motor->checksum = STEP_MOTOR_CHECKSUM_FIXED_6B;
    motor->rx_byte = 0U;
    StepMotor_ResetRxFrame(motor);
    motor->response_ready = false;
}

void StepMotor_SetChecksum(StepMotor_t *motor, StepMotor_Checksum_t checksum)
{
    if (motor != NULL) {
        motor->checksum = checksum;
    }
}

HAL_StatusTypeDef StepMotor_StartReceive(StepMotor_t *motor)
{
    if (!StepMotor_IsValid(motor)) {
        return HAL_ERROR;
    }

    StepMotor_ResetRxFrame(motor);
    motor->response_ready = false;
    return HAL_UART_Receive_IT(motor->uart, &motor->rx_byte, 1U);
}

void StepMotor_OnRxComplete(StepMotor_t *motor)
{
    uint8_t received;

    if (!StepMotor_IsValid(motor)) {
        return;
    }

    received = motor->rx_byte;
    if (!motor->response_ready) {
        if (motor->rx_length == 0U) {
            if (received == motor->address) {
                motor->rx_frame[motor->rx_length++] = received;
            }
        } else if (motor->rx_length == 1U) {
            motor->rx_frame[motor->rx_length++] = received;
            motor->rx_expected_length = (received == STEP_MOTOR_FUNC_READ_POSITION) ?
                                       8U : 4U;
        } else if (motor->rx_length < motor->rx_expected_length) {
            motor->rx_frame[motor->rx_length++] = received;
            if (motor->rx_length == motor->rx_expected_length) {
                motor->response_ready = true;
            }
        } else {
            StepMotor_ResetRxFrame(motor);
        }
    }

    (void)HAL_UART_Receive_IT(motor->uart, &motor->rx_byte, 1U);
}

bool StepMotor_TakeResponse(StepMotor_t *motor, uint8_t *frame,
                            uint8_t *length)
{
    uint32_t primask;
    uint8_t index;
    uint8_t frame_length;

    if ((!StepMotor_IsValid(motor)) || (frame == NULL) || (length == NULL)) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (!motor->response_ready) {
        if (primask == 0U) {
            __enable_irq();
        }
        return false;
    }

    frame_length = motor->rx_length;
    for (index = 0U; index < frame_length; ++index) {
        frame[index] = motor->rx_frame[index];
    }
    *length = frame_length;
    StepMotor_ResetRxFrame(motor);
    motor->response_ready = false;

    if (primask == 0U) {
        __enable_irq();
    }
    return true;
}

HAL_StatusTypeDef StepMotor_Enable(const StepMotor_t *motor, bool enable)
{
    uint8_t frame[6] = {0U};

    if (!StepMotor_IsValid(motor)) {
        return HAL_ERROR;
    }

    frame[0] = motor->address;
    frame[1] = STEP_MOTOR_FUNC_ENABLE;
    frame[2] = STEP_MOTOR_ENABLE_MAGIC;
    frame[3] = enable ? 1U : 0U;
    frame[4] = 0U;

    return StepMotor_Send(motor, frame, sizeof(frame));
}

HAL_StatusTypeDef StepMotor_StopNow(const StepMotor_t *motor)
{
    uint8_t frame[5] = {0U};

    if (!StepMotor_IsValid(motor)) {
        return HAL_ERROR;
    }

    frame[0] = motor->address;
    frame[1] = STEP_MOTOR_FUNC_STOP;
    frame[2] = STEP_MOTOR_STOP_MAGIC;
    frame[3] = 0U;

    return StepMotor_Send(motor, frame, sizeof(frame));
}

HAL_StatusTypeDef StepMotor_ResetCurrentPosition(const StepMotor_t *motor)
{
    uint8_t frame[4] = {0U};

    if (!StepMotor_IsValid(motor)) {
        return HAL_ERROR;
    }

    frame[0] = motor->address;
    frame[1] = STEP_MOTOR_FUNC_RESET_POSITION;
    frame[2] = STEP_MOTOR_RESET_POSITION_MAGIC;

    return StepMotor_Send(motor, frame, sizeof(frame));
}

HAL_StatusTypeDef StepMotor_RequestActualPosition(const StepMotor_t *motor)
{
    uint8_t frame[3] = {0U};

    if (!StepMotor_IsValid(motor)) {
        return HAL_ERROR;
    }

    frame[0] = motor->address;
    frame[1] = STEP_MOTOR_FUNC_READ_POSITION;

    return StepMotor_Send(motor, frame, sizeof(frame));
}

HAL_StatusTypeDef StepMotor_MoveRelativePulses(const StepMotor_t *motor,
                                                StepMotor_Direction_t direction,
                                                uint16_t speed_rpm,
                                                uint8_t acceleration,
                                                uint32_t pulses)
{
    return StepMotor_MovePulses(motor, direction, speed_rpm, acceleration,
                                pulses, STEP_MOTOR_MOTION_RELATIVE_CURRENT);
}

HAL_StatusTypeDef StepMotor_MoveAbsolutePulses(const StepMotor_t *motor,
                                                StepMotor_Direction_t direction,
                                                uint16_t speed_rpm,
                                                uint8_t acceleration,
                                                uint32_t pulses)
{
    return StepMotor_MovePulses(motor, direction, speed_rpm, acceleration,
                                pulses, STEP_MOTOR_MOTION_ABSOLUTE);
}

HAL_StatusTypeDef StepMotor_MoveRelativeDegrees(const StepMotor_t *motor,
                                                 float motor_degrees,
                                                 uint16_t speed_rpm,
                                                 uint8_t acceleration)
{
    StepMotor_Direction_t direction;
    uint32_t pulses;

    if (!StepMotor_IsValid(motor)) {
        return HAL_ERROR;
    }

    pulses = StepMotor_DegreesToPulses(motor, motor_degrees);
    if (pulses == 0U) {
        return HAL_OK;
    }

    direction = (motor_degrees < 0.0f) ? STEP_MOTOR_DIR_CCW : STEP_MOTOR_DIR_CW;
    return StepMotor_MoveRelativePulses(motor, direction, speed_rpm,
                                        acceleration, pulses);
}

HAL_StatusTypeDef StepMotor_MoveAbsoluteDegrees(const StepMotor_t *motor,
                                                 float motor_degrees,
                                                 uint16_t speed_rpm,
                                                 uint8_t acceleration)
{
    StepMotor_Direction_t direction;
    uint32_t pulses;

    if (!StepMotor_IsValid(motor)) {
        return HAL_ERROR;
    }

    pulses = StepMotor_DegreesToPulses(motor, motor_degrees);
    direction = (motor_degrees < 0.0f) ? STEP_MOTOR_DIR_CCW : STEP_MOTOR_DIR_CW;

    return StepMotor_MoveAbsolutePulses(motor, direction, speed_rpm,
                                        acceleration, pulses);
}

StepMotor_Response_t StepMotor_ParseControlResponse(const StepMotor_t *motor,
                                                     const uint8_t *frame,
                                                     uint16_t length,
                                                     uint8_t expected_function)
{
    if ((!StepMotor_IsValid(motor)) || (frame == NULL) || (length != 4U) ||
        (frame[0] != motor->address) || (frame[3] !=
        StepMotor_CalculateChecksum(motor, frame, length - 1U))) {
        return STEP_MOTOR_RESPONSE_INVALID;
    }

    if ((frame[1] == expected_function) && (frame[2] == STEP_MOTOR_ACK_STATUS)) {
        return STEP_MOTOR_RESPONSE_ACK;
    }

    if ((frame[1] == STEP_MOTOR_FUNC_POSITION) && (frame[2] == 0x9FU)) {
        return STEP_MOTOR_RESPONSE_REACHED;
    }

    if ((frame[1] == expected_function) && (frame[2] == STEP_MOTOR_REJECT_STATUS)) {
        return STEP_MOTOR_RESPONSE_REJECTED;
    }

    if ((frame[1] == STEP_MOTOR_ERROR_FUNCTION) &&
        (frame[2] == STEP_MOTOR_ERROR_STATUS)) {
        return STEP_MOTOR_RESPONSE_ERROR;
    }

    return STEP_MOTOR_RESPONSE_INVALID;
}

bool StepMotor_ParseActualPosition(const StepMotor_t *motor, const uint8_t *frame,
                                   uint16_t length, int32_t *position_units)
{
    uint32_t magnitude;

    if ((!StepMotor_IsValid(motor)) || (frame == NULL) ||
        (position_units == NULL) || (length != 8U) ||
        (frame[0] != motor->address) ||
        (frame[1] != STEP_MOTOR_FUNC_READ_POSITION) ||
        (frame[7] != StepMotor_CalculateChecksum(motor, frame, length - 1U))) {
        return false;
    }

    magnitude = ((uint32_t)frame[3] << 24U) |
                ((uint32_t)frame[4] << 16U) |
                ((uint32_t)frame[5] << 8U) |
                (uint32_t)frame[6];

    if (magnitude > 0x7FFFFFFFUL) {
        return false;
    }

    *position_units = (frame[2] == 0U) ? (int32_t)magnitude : -(int32_t)magnitude;
    return true;
}

float StepMotor_PositionUnitsToDegrees(int32_t position_units)
{
    return ((float)position_units * 360.0f) /
           (float)STEP_MOTOR_ENCODER_UNITS_PER_REV;
}
