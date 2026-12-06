#include "gpio.h"
#include "tim.h"

//ARR+1=1200,CCR取值范围在0~1199

//引脚
#define motor1_1 motor1_1_Pin
#define motor1_2 motor1_2_Pin
#define motor2_1 motor2_1_Pin
#define motor2_2 motor2_2_Pin
#define motor3_1 motor3_1_Pin
#define motor3_2 motor3_2_Pin
#define motor4_1 motor4_1_Pin
#define motor4_2 motor4_2_Pin

//GPIOX
#define GPIO_motor1_1 motor1_1_GPIO_Port
#define GPIO_motor1_2 motor1_2_GPIO_Port
#define GPIO_motor2_1 motor2_1_GPIO_Port
#define GPIO_motor2_2 motor2_2_GPIO_Port
#define GPIO_motor3_1 motor3_1_GPIO_Port
#define GPIO_motor3_2 motor3_2_GPIO_Port
#define GPIO_motor4_1 motor4_1_GPIO_Port
#define GPIO_motor4_2 motor4_2_GPIO_Port


#define MOTOR1_PWM_CHANNEL TIM_CHANNEL_1
#define MOTOR3_PWM_CHANNEL TIM_CHANNEL_3

//电机3-->左轮
//电机4-->右轮


void Motor_SetSpeed1(int16_t Speed1)
{
	uint16_t pwm_value1 = 0;
	
	if (Speed1 >= 0)							//如果设置正转的速度值
	{
		HAL_GPIO_WritePin(GPIO_motor1_2, motor1_2,GPIO_PIN_SET);	  //motor1_1置高电平
		HAL_GPIO_WritePin(GPIO_motor1_1, motor1_1,GPIO_PIN_RESET);	//motor1_2置低电平，设置方向为正转
		pwm_value1 = Speed1;		//PWM设置为速度值
	}
	else									//否则，即设置反转的速度值
	{
		HAL_GPIO_WritePin(GPIO_motor1_2, motor1_2,GPIO_PIN_RESET);	//motor1_1置低电平
		HAL_GPIO_WritePin(GPIO_motor1_1, motor1_1,GPIO_PIN_SET);	  //motor1_2置高电平，设置方向为反转
		pwm_value1 = -Speed1;			//PWM设置为负的速度值，因为此时速度值为负数，而PWM只能给正数
	}
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, pwm_value1);
}

void Motor_SetSpeed2(int16_t Speed2)
{
	uint16_t pwm_value2 = 0;
	
	if (Speed2 >= 0)							//如果设置正转的速度值
	{
		HAL_GPIO_WritePin(GPIO_motor2_1, motor2_1,GPIO_PIN_SET);	  //motor2_1置高电平
		HAL_GPIO_WritePin(GPIO_motor2_2, motor2_2,GPIO_PIN_RESET);	//motor2_2置低电平，设置方向为正转
		 pwm_value2 = Speed2;		//PWM设置为速度值
	}
	else									//否则，即设置反转的速度值
	{
		HAL_GPIO_WritePin(GPIO_motor2_1, motor2_1,GPIO_PIN_RESET);	//motor2_1置低电平
		HAL_GPIO_WritePin(GPIO_motor2_2, motor2_2,GPIO_PIN_SET);	  //motor2_2置高电平，设置方向为反转
		 pwm_value2 = -Speed2;			//PWM设置为负的速度值，因为此时速度值为负数，而PWM只能给正数
	}
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, pwm_value2);
}

void Motor_SetSpeed3(int16_t Speed3)
{
    uint16_t pwm_value3 = 0;

    if (Speed3 >= 0) // 正转
    {
			 HAL_GPIO_WritePin(GPIO_motor3_1, motor3_1, GPIO_PIN_SET);
       HAL_GPIO_WritePin(GPIO_motor3_2, motor3_2, GPIO_PIN_RESET);
      
       pwm_value3 = Speed3; // 直接使用速度值作为PWM占空比
    }
    else // 反转
    {
			 HAL_GPIO_WritePin(GPIO_motor3_1, motor3_1, GPIO_PIN_RESET);
       HAL_GPIO_WritePin(GPIO_motor3_2, motor3_2, GPIO_PIN_SET);
			 pwm_value3 = -Speed3; // 取速度的绝对值作为PWM占空比
        
    }

    // 【关键修改】使用HAL库宏来设置TIM8通道3的比较寄存器值
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, pwm_value3);
}

//void Motor_SetSpeed3(int16_t Speed3)
//{
//	if (Speed3 >= 0)							//如果设置正转的速度值
//	{
//		HAL_GPIO_WritePin(GPIO_motor3_1, motor3_1,GPIO_PIN_SET);	  //motor3_1置高电平
//		HAL_GPIO_WritePin(GPIO_motor3_2, motor3_2,GPIO_PIN_RESET);	//motor3_2置低电平，设置方向为正转
//		TIM_PWM3->TIM_PWM3_CCR = Speed3;		//PWM设置为速度值
//	}
//	else									//否则，即设置反转的速度值
//	{
//		HAL_GPIO_WritePin(GPIO_motor3_1, motor3_1,GPIO_PIN_RESET);	//motor3_1置低电平
//		HAL_GPIO_WritePin(GPIO_motor3_2, motor3_2,GPIO_PIN_SET);	  //motor3_2置高电平，设置方向为反转
//		TIM_PWM3->TIM_PWM3_CCR = -Speed3;			//PWM设置为负的速度值，因为此时速度值为负数，而PWM只能给正数
//	}
//}

void Motor_SetSpeed4(int16_t Speed4)
{
	uint16_t pwm_value4 = 0;
	if (Speed4 >= 0)							//如果设置正转的速度值
	{
		HAL_GPIO_WritePin(GPIO_motor4_2, motor4_2,GPIO_PIN_RESET);	//motor4_1置低电平
		HAL_GPIO_WritePin(GPIO_motor4_1, motor4_1,GPIO_PIN_SET);	  //motor4_2置高电平，设置方向为正转
	  pwm_value4 = Speed4;		//PWM设置为速度值
	}
	else									//否则，即设置反转的速度值
	{
		
		HAL_GPIO_WritePin(GPIO_motor4_2, motor4_2,GPIO_PIN_SET);	  //motor4_1置高电平
		HAL_GPIO_WritePin(GPIO_motor4_1, motor4_1,GPIO_PIN_RESET);	//motor4_2置低电平，设置方向为反转
		pwm_value4 = -Speed4;			//PWM设置为负的速度值，因为此时速度值为负数，而PWM只能给正数
		
	}
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1 , pwm_value4);
}




