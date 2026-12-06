#ifndef __KEY_H
#define __KEY_H

// --- 1. 状态定义 (已修复非法字符和重复定义) ---
typedef enum {
    OPTION_FREE = 0,      // 0: 待机/空闲
    OPTION_1,      // 1: 基础部分
    OPTION_2,        // 2: 发挥部分
    OPTION_MAX            // 4: 边界值，用于判断循环
} Option_t;

typedef enum {
    MODE_FREE = 0,        // 0: 待机
    MODE_1,        // 1: 基础部分
    MODE_2,          // 2:发挥部分
} Mode_t;

// --- 2. 全局变量 ---
extern Option_t Selected_Option ; // 当前选中的菜单项
extern Mode_t System_Mode ;         // 当前实际运行的模式

void Key_Init(void);
uint8_t Key_GetNum(void);
void Key_Tick(void);
void Menu_StateMachine(void);

/* Long presses are emitted on release after approximately 0.8 s. */
#define KEY_EVENT_K1_LONG_PRESS 4U
#define KEY_EVENT_K2_LONG_PRESS 5U
#define KEY_EVENT_K3_LONG_PRESS 6U

#endif
