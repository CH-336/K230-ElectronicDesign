#ifndef __SENSOR_H
#define __SENSOR_H

// 定义传感器PIN
#define SENSOR_PIN_0  Turn_L2_Pin
#define SENSOR_PIN_1  Turn_L1_Pin
#define SENSOR_PIN_2  Turn_M_Pin
#define SENSOR_PIN_3  Turn_R1_Pin
#define SENSOR_PIN_4  Turn_R2_Pin
#define SENSOR_PIN_5  GPIO_Pin_(x)
#define SENSOR_PIN_6  GPIO_Pin_(x)
#define SENSOR_PIN_7  GPIO_Pin_(x)

//定义传感器的GPIO
#define SENSOR_GPIO_0  GPIOE
#define SENSOR_GPIO_1  GPIOE
#define SENSOR_GPIO_2  GPIOE
#define SENSOR_GPIO_3  GPIOE
#define SENSOR_GPIO_4  GPIOE
#define SENSOR_GPIO_5  GPIO(x)
#define SENSOR_GPIO_6  GPIO(x)
#define SENSOR_GPIO_7  GPIO(x)

// 传感器编号
#define SENSOR_L2  0x10  // 0001 0000
#define SENSOR_L1  0x08  // 0000 1000
#define SENSOR_C   0x04  // 0000 0100
#define SENSOR_R1  0x02  // 0000 0010
#define SENSOR_R2  0x01  // 0000 0001



void Sensor_Tick(void);
float Sensor_GetError(void);
uint8_t Read_Sensor(void);

#endif
