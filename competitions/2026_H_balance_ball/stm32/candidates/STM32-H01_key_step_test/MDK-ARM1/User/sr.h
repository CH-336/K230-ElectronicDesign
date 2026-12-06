#ifndef __SR_H
#define __SR_H

#include "main.h"
#include <stdbool.h>

#define SR04_TRIG_PORT       GPIOA
#define SR04_TRIG_PIN        GPIO_PIN_4
#define SR04_ECHO_TIM        htim5
#define SR04_ECHO_CHANNEL    TIM_CHANNEL_1

/* 声速参数：340m/s @15℃，可按温度补偿 */
#define SR04_SOUND_SPEED_CM_US   0.034f   /* cm/μs */
#define SR04_MEASURE_TIMEOUT_MS  50       /* 最大测量等待时间 */

typedef enum {
    SR04_IDLE = 0,
    SR04_WAIT_RISING,
    SR04_WAIT_FALLING,
    SR04_DONE,
    SR04_TIMEOUT
} SR04_State_t;

void SR04_Init(void);
bool SR04_Measure(float *distance_cm);
float SR04_GetDistance_Blocking(void);

#endif