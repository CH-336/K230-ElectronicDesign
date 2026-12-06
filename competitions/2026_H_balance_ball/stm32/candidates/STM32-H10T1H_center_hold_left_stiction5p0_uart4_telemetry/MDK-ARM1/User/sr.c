#include "sr.h"
#include "tim.h"

static volatile uint32_t sr04_capture_rising = 0;
static volatile uint32_t sr04_capture_falling = 0;
static volatile SR04_State_t sr04_state = SR04_IDLE;

/**
 * @brief 初始化：启动输入捕获中断
 */
void SR04_Init(void)
{
    HAL_TIM_IC_Start_IT(&SR04_ECHO_TIM, SR04_ECHO_CHANNEL);
    sr04_state = SR04_IDLE;
}

/**
 * @brief 定时器输入捕获中断回调（核心精度来源）
 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != SR04_ECHO_TIM.Instance) return;
    if (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1) return;

    switch (sr04_state)
    {
        case SR04_WAIT_RISING:
        {
            sr04_capture_rising = HAL_TIM_ReadCapturedValue(htim, SR04_ECHO_CHANNEL);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, SR04_ECHO_CHANNEL, TIM_INPUTCHANNELPOLARITY_FALLING);
            sr04_state = SR04_WAIT_FALLING;
            break;
        }

        case SR04_WAIT_FALLING:
        {
            sr04_capture_falling = HAL_TIM_ReadCapturedValue(htim, SR04_ECHO_CHANNEL);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, SR04_ECHO_CHANNEL, TIM_INPUTCHANNELPOLARITY_RISING);
            sr04_state = SR04_DONE;
            break;
        }

        default:
            break;
    }
}

/**
 * @brief 发送触发脉冲（严格 15μs）
 */
static void SR04_Trigger(void)
{
    HAL_GPIO_WritePin(SR04_TRIG_PORT, SR04_TRIG_PIN, GPIO_PIN_SET);
    
    uint32_t start = DWT->CYCCNT;
    uint32_t delay_ticks = (SystemCoreClock / 1000000) * 15;
    while ((DWT->CYCCNT - start) < delay_ticks);
    
    HAL_GPIO_WritePin(SR04_TRIG_PORT, SR04_TRIG_PIN, GPIO_PIN_RESET);
}

/**
 * @brief 非阻塞测量
 */
bool SR04_Measure(float *distance_cm)
{
    static uint32_t sr04_trigger_time = 0;
    uint32_t duration;

    switch (sr04_state)
    {
        case SR04_IDLE:
        {
            sr04_state = SR04_WAIT_RISING;
            sr04_trigger_time = HAL_GetTick();
            SR04_Trigger();
            return false;
        }

        case SR04_WAIT_RISING:
        case SR04_WAIT_FALLING:
        {
            if (HAL_GetTick() - sr04_trigger_time > SR04_MEASURE_TIMEOUT_MS)
            {
                sr04_state = SR04_TIMEOUT;
            }
            return false;
        }

        case SR04_DONE:
        {
            if (sr04_capture_falling >= sr04_capture_rising)
            {
                duration = sr04_capture_falling - sr04_capture_rising;
            }
            else
            {
                duration = (0xFFFF - sr04_capture_rising) + sr04_capture_falling + 1;
            }

            *distance_cm = (duration * SR04_SOUND_SPEED_CM_US) / 2.0f;

            if (*distance_cm < 2.0f || *distance_cm > 400.0f)
            {
                *distance_cm = -1.0f;
            }

            sr04_state = SR04_IDLE;
            return true;
        }

        case SR04_TIMEOUT:
        default:
        {
            *distance_cm = -1.0f;
            sr04_state = SR04_IDLE;
            return true;
        }
    }
}

