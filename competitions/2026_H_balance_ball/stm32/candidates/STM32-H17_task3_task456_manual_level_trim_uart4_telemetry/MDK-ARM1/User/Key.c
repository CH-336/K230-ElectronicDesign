#include "gpio.h"
#include "Key.h"

// --- 硬件宏定义 ---
// 确保这些宏在 gpio.h 中已经定义，否则会报错
#define GPIO_Port_Key1  Key1_GPIO_Port
#define GPIO_Port_Key2  Key2_GPIO_Port
#define GPIO_Port_Key3  Key3_GPIO_Port

#define Pin_Key1 Key1_Pin
#define Pin_Key2 Key2_Pin
#define Pin_Key3 Key3_Pin

uint8_t Key_Num;  // 全局变量，存储按键触发值

/**
 * @brief  按键模块初始化函数
 */
void Key_Init(void)
{
    MX_GPIO_Init();
}

/**
 * @brief  获取按键触发值
 */
uint8_t Key_GetNum(void)
{
    uint8_t Temp;
    if(Key_Num != 0)
    {
        Temp = Key_Num;
        Key_Num = 0;
        return Temp;
    }
    return 0;
}

/**
 * @brief  读取当前按键物理状态
 */
uint8_t Key_GetState(void)
{
    // 假设按键按下为低电平 (0)
    if(HAL_GPIO_ReadPin(GPIO_Port_Key1, Pin_Key1) == GPIO_PIN_RESET)
    {
        return 1;
    }
    else if(HAL_GPIO_ReadPin(GPIO_Port_Key2, Pin_Key2) == GPIO_PIN_RESET)
    {
        return 2;
    }
    else if(HAL_GPIO_ReadPin(GPIO_Port_Key3, Pin_Key3) == GPIO_PIN_RESET)
    {
        return 3;
    }
    return 0;
}

/**
 * @brief  按键消抖处理函数 (需在1ms定时器中断中调用)
 */
void Key_Tick(void)
{
    static uint8_t Count;
    static uint8_t CurState;
    static uint8_t PreState;
    static uint8_t PressTicks;
    
    Count++;
    if(Count >= 20) // 20ms 消抖周期
    {
        Count = 0;
        PreState = CurState;
        CurState = Key_GetState();
        if (CurState != 0U)
        {
            if (PressTicks < 255U)
            {
                PressTicks++;
            }
        }
        
        // 检测按键释放沿
        if(CurState == 0 && PreState != 0)
        {
            if ((PreState == 1U) && (PressTicks >= 40U))
            {
                Key_Num = KEY_EVENT_K1_LONG_PRESS;
            }
            else if ((PreState == 2U) && (PressTicks >= 40U))
            {
                Key_Num = KEY_EVENT_K2_LONG_PRESS;
            }
            else if ((PreState == 3U) && (PressTicks >= 40U))
            {
                Key_Num = KEY_EVENT_K3_LONG_PRESS;
            }
            else
            {
                Key_Num = PreState;
            }
            PressTicks = 0U;
        }
    }
}

/**
 * @brief  菜单状态机处理函数
 */
void Menu_StateMachine(void) {
    uint8_t Key_Val = Key_GetNum(); // 获取按键值
    // --- 按键处理逻辑 ---
    if (Key_Val != 0) {
        switch (Key_Val) {
            case 1: // 按键1：滑动选择
                Selected_Option++; 
                if(Selected_Option >= OPTION_MAX) 
                {
                    Selected_Option = OPTION_FREE; // 循环回到第一个选项
                }
                break;

            case 2: // 按键2：确认
                System_Mode = (Mode_t)Selected_Option; // 将选中的菜单项赋值给运行模式
                break;

            case 3: // 按键3：复位
                // 修正：复位应该回到 FREE (待机) 状态，而不是 TRACKING
                System_Mode = MODE_FREE;
                Selected_Option = OPTION_FREE;
                break;
        }
    }

    // --- 系统执行逻辑 ---
    // 这里根据你的 System_Mode 执行不同的任务
    // 注意：这部分代码放在主循环里，或者根据需要放在中断里
//    switch (System_Mode) {
//        case MODE_FREE:
//            // 待机：什么都不做
//            break;

//        case MODE_TRACKING:
//            // 执行 PID 循迹
//            break;

//        case MODE_VISION:
//            // 执行 视觉+PID
//            break;

//        case MODE_ELSE:
//            // 执行其他事件
//            break;

//        default:
//            System_Mode = MODE_FREE;
//            break;
//    }
}
