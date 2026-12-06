#ifndef __ENCODER_H
#define __ENCODER_H

// 1. 声明外部全局变量，让其他地方可以访问
extern volatile float SpeedL; // 左轮速度
extern volatile float SpeedR; // 右轮速度
	
void Encoder_Init(void);
int16_t EncoderR_Get(void);
int16_t EncoderL_Get(void);
void Encoder_Tick(void);

#endif
