#ifndef __K230SERIAL_H
#define __K230SERIAL_H

#include <stdbool.h>
#include <stdint.h>

#define K230_BALL_POSITION_LIMIT_CENTICM  1250
#define K230_BALL_STALE_TIMEOUT_MS         100U

typedef struct
{
    int16_t position_centicm;
    uint32_t timestamp_ms;
    uint32_t sequence;
    bool valid;
} K230_BallMeasurement_t;

void K230_ProtocolReset(void);
void K230_RxHandler(uint8_t byte);
bool K230_GetBallMeasurement(K230_BallMeasurement_t *measurement);

#endif
