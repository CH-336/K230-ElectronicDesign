#include "gpio.h"
#include "bsp_system.h"
#include "sensor.h"

/* 传感器权重（用于计算位置误差） */
#define W_L2    -10.0f
#define W_L1    -4.0f
#define W_M      0.0f
#define W_R1     4.0f
#define W_R2     10.0f

/*传感器个数*/
#define SENSOR_NUM   5

/* 传感器状态: 1=白, 0=黑(检测到线) */
uint8_t sensor_state[SENSOR_NUM];
float sensor_position_error = 0;    // 位置误差
uint8_t sensor_line_count = 0;      // 检测到线的传感器数量

uint8_t Read_Sensor(void)
{
    uint8_t data = 0;

    // 检查每个引脚的电平状态
    if (HAL_GPIO_ReadPin(SENSOR_GPIO_0, SENSOR_PIN_0) == GPIO_PIN_SET) { data |= (1 << 4); }
    if (HAL_GPIO_ReadPin(SENSOR_GPIO_1, SENSOR_PIN_1) == GPIO_PIN_SET) { data |= (1 << 3); }
    if (HAL_GPIO_ReadPin(SENSOR_GPIO_2, SENSOR_PIN_2) == GPIO_PIN_SET) { data |= (1 << 2); }
    if (HAL_GPIO_ReadPin(SENSOR_GPIO_3, SENSOR_PIN_3) == GPIO_PIN_SET) { data |= (1 << 1); }
    if (HAL_GPIO_ReadPin(SENSOR_GPIO_4, SENSOR_PIN_4) == GPIO_PIN_SET) { data |= (1 << 0); }
    
    return data;
}

/**
 * @brief 将传感器状态转换为循迹误差
 * @param sensor_position_error
 * @return 误差值，范围[-10, 10]。负=偏左，正=偏右，0=正中
 */
float Sensor_GetError(void)
{
		static float Error;
     // 读取GPIO状态 (低电平=检测到黑线)
    sensor_state[0] = (HAL_GPIO_ReadPin(SENSOR_GPIO_0, SENSOR_PIN_0) == GPIO_PIN_SET) ? 1 : 0;
    sensor_state[1] = (HAL_GPIO_ReadPin(SENSOR_GPIO_1, SENSOR_PIN_1) == GPIO_PIN_SET) ? 1 : 0;
    sensor_state[2] = (HAL_GPIO_ReadPin(SENSOR_GPIO_2, SENSOR_PIN_2)  == GPIO_PIN_SET) ? 1 : 0;
    sensor_state[3] = (HAL_GPIO_ReadPin(SENSOR_GPIO_3, SENSOR_PIN_3) == GPIO_PIN_SET) ? 1 : 0;
    sensor_state[4] = (HAL_GPIO_ReadPin(SENSOR_GPIO_4, SENSOR_PIN_4) == GPIO_PIN_SET) ? 1 : 0;
    
    // 计算加权位置
    float weighted_sum = 0;
    uint8_t active_count = 0;
    
    if (sensor_state[0]) { weighted_sum += W_L2; active_count++; }
    if (sensor_state[1]) { weighted_sum += W_L1; active_count++; }
    if (sensor_state[2]) { weighted_sum += W_M;  active_count++; }
    if (sensor_state[3]) { weighted_sum += W_R1; active_count++; }
    if (sensor_state[4]) { weighted_sum += W_R2; active_count++; }
    
    sensor_line_count = active_count;
    
    if (active_count > 0) {
        sensor_position_error = weighted_sum / active_count;
    }
    // 丢线时保持上次的 error（在主循环中处理）
		Error=sensor_position_error;
		return Error;
}

//void Sensor_Tick(void)
//{
//	static uint8_t Count=0;
//	static uint8_t Data=0;
//	
//	Count++;
//	
//	if(Count>=20)
//	{
//		
//	}

//}
