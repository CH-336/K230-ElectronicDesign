#include "K230serial.h"
#include "main.h"

#define K230_FRAME_MAX_LENGTH  10U

static uint8_t frame_buffer[K230_FRAME_MAX_LENGTH];
static uint8_t frame_length;
static bool frame_collecting;

static volatile int16_t ball_position_centicm;
static volatile uint32_t ball_timestamp_ms;
static volatile uint32_t ball_sequence;
static volatile bool ball_valid;

static bool K230_IsDigit(uint8_t value)
{
    return (value >= (uint8_t)'0') && (value <= (uint8_t)'9');
}

static void K230_PublishInvalid(void)
{
    ball_valid = false;
    ball_timestamp_ms = HAL_GetTick();
    ++ball_sequence;
}

static void K230_ParseCompletedFrame(void)
{
    int16_t magnitude;
    int16_t signed_position;

    if ((frame_length == 3U) &&
        (frame_buffer[0] == (uint8_t)'$') &&
        (frame_buffer[1] == (uint8_t)'N') &&
        (frame_buffer[2] == (uint8_t)'#')) {
        K230_PublishInvalid();
        return;
    }

    if ((frame_length != K230_FRAME_MAX_LENGTH) ||
        (frame_buffer[0] != (uint8_t)'$') ||
        (frame_buffer[1] != (uint8_t)'B') ||
        (frame_buffer[2] != (uint8_t)',') ||
        ((frame_buffer[3] != (uint8_t)'+') &&
         (frame_buffer[3] != (uint8_t)'-')) ||
        !K230_IsDigit(frame_buffer[4]) ||
        !K230_IsDigit(frame_buffer[5]) ||
        (frame_buffer[6] != (uint8_t)'.') ||
        !K230_IsDigit(frame_buffer[7]) ||
        !K230_IsDigit(frame_buffer[8]) ||
        (frame_buffer[9] != (uint8_t)'#')) {
        return;
    }

    magnitude = (int16_t)(
        ((int16_t)(frame_buffer[4] - (uint8_t)'0') * 1000) +
        ((int16_t)(frame_buffer[5] - (uint8_t)'0') * 100) +
        ((int16_t)(frame_buffer[7] - (uint8_t)'0') * 10) +
        (int16_t)(frame_buffer[8] - (uint8_t)'0'));

    if (magnitude > K230_BALL_POSITION_LIMIT_CENTICM) {
        return;
    }

    signed_position = (frame_buffer[3] == (uint8_t)'-') ?
                      (int16_t)-magnitude : magnitude;
    ball_position_centicm = signed_position;
    ball_timestamp_ms = HAL_GetTick();
    ball_valid = true;
    ++ball_sequence;
}

void K230_ProtocolReset(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    frame_length = 0U;
    frame_collecting = false;
    ball_position_centicm = 0;
    ball_timestamp_ms = 0U;
    ball_sequence = 0U;
    ball_valid = false;
    if (primask == 0U) {
        __enable_irq();
    }
}

void K230_RxHandler(uint8_t byte)
{
    if (byte == (uint8_t)'$') {
        frame_buffer[0] = byte;
        frame_length = 1U;
        frame_collecting = true;
        return;
    }

    if (!frame_collecting) {
        return;
    }

    if (frame_length >= K230_FRAME_MAX_LENGTH) {
        frame_length = 0U;
        frame_collecting = false;
        return;
    }

    frame_buffer[frame_length++] = byte;
    if (byte == (uint8_t)'#') {
        K230_ParseCompletedFrame();
        frame_length = 0U;
        frame_collecting = false;
    }
}

bool K230_GetBallMeasurement(K230_BallMeasurement_t *measurement)
{
    uint32_t primask;

    if (measurement == NULL) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    measurement->position_centicm = ball_position_centicm;
    measurement->timestamp_ms = ball_timestamp_ms;
    measurement->sequence = ball_sequence;
    measurement->valid = ball_valid;
    if (primask == 0U) {
        __enable_irq();
    }
    return true;
}
