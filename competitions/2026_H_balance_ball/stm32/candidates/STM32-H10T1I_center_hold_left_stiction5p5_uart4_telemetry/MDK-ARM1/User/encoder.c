#include "tim.h"
#include "encoder.h"

#define a  0.7f   //滤波系数（0~1）

volatile int16_t SpeedL_raw;
volatile int16_t SpeedR_raw; 

volatile float SpeedL;
volatile float SpeedR;

void Encoder_Init(void)
{
	HAL_TIM_Encoder_Start(&htim1,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim5,TIM_CHANNEL_ALL);
//	HAL_TIM_Encoder_Start(&htim,TIM_CHANNEL_ALL);
}


int16_t EncoderL_Get(void)
{
	// 读取当前计数值（有符号，正转递增，反转递减）
	int16_t encoder_count_L = -(int16_t)__HAL_TIM_GET_COUNTER(&htim1);
	
	__HAL_TIM_SET_COUNTER(&htim1, 0); 
	return encoder_count_L;
}

int16_t EncoderR_Get(void)
{
	// 读取当前计数值（有符号，正转递增，反转递减）
	int16_t encoder_count_R = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
	
	__HAL_TIM_SET_COUNTER(&htim4, 0); 
	return encoder_count_R;
}

void Encoder_Tick(void)
{
	static uint8_t count1;
	static float filt_L=0,filt_R=0;
	
	count1++;
	
	//50ms一次读取
	if(count1>=20)
	{
		count1=0;
		
		SpeedR=EncoderR_Get();//右电机的计数
		SpeedL=EncoderL_Get();//左电机的计数
		
		filt_L=a*filt_L+(1-a)*SpeedL;
		filt_R=a*filt_R+(1-a)*SpeedR;
		
		SpeedL=filt_L;
		SpeedR=filt_R;
		
	}
	
}
