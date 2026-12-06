#ifndef __JY61P_H
#define __JY61P_H

#include "stdint.h"

/* JY61P 数据结构体 */
typedef struct {
    float Acc[3];      // X,Y,Z轴 加速度 (g)
    float Gyro[3];     // X,Y,Z轴 角速度 (°/s)
    float Angle[3];    // X,Y,Z轴 角度 (°) (Roll, Pitch, Yaw)
    float Temp;        // 温度 (℃)
} JY61P_Data_t;

/* 全局数据，中断实时更新，主循环直接读取 */
extern JY61P_Data_t g_jy61p_data;

void JY61P_Init(void);
void JY61P_RxByte(uint8_t byte);

#endif
