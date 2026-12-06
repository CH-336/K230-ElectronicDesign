#include "jy61p.h"
#include "string.h"

//#define JY61P_HEAD      0x55    // 帧头
//#define JY61P_ANGLE     0x53    // 角度数据包标识
//#define JY61P_LEN       11      // 每帧固定11字节

//JY61P_Angle_t g_jy61p_angle = {0};

//typedef struct {
//    uint8_t buf[JY61P_LEN];
//    uint8_t idx;
//    uint8_t state;  // 0:等帧头, 1:等类型, 2:收数据
//} JY61P_Rx_t;

//static JY61P_Rx_t rx = {0};

///* 校验和：前10字节累加和应等于第11字节 */
//static uint8_t JY61P_Sum(uint8_t *data, uint8_t len)
//{
//    uint8_t sum = 0;
//    for(uint8_t i = 0; i < len; i++) sum += data[i];
//    return sum;
//}

//void JY61P_Init(void)
//{
//    memset(&g_jy61p_angle, 0, sizeof(g_jy61p_angle));
//    memset(&rx, 0, sizeof(rx));
//}

///**
// * @brief 单字节接收处理，在 HAL_UART_RxCpltCallback 中调用
// */
//void JY61P_RxByte(uint8_t byte)
//{
//    switch(rx.state)
//    {
//        case 0: // 等待帧头 0x55
//            if(byte == JY61P_HEAD) {
//                rx.buf[0] = byte;
//                rx.idx = 1;
//                rx.state = 1;
//            }
//            break;
//            
//        case 1: // 等待数据类型
//            rx.buf[1] = byte;
//            rx.idx = 2;
//            rx.state = 2;
//            break;
//            
//        case 2: // 接收剩余 9 字节
//            rx.buf[rx.idx++] = byte;
//            if(rx.idx >= JY61P_LEN) {
//                if(JY61P_Sum(rx.buf, 10) == rx.buf[10]) {
//                    /* 只解析角度包，其他包自动丢弃 */
//                    if(rx.buf[1] == JY61P_ANGLE) {
//                        int16_t raw_r = (int16_t)((rx.buf[3] << 8) | rx.buf[2]);
//                        int16_t raw_p = (int16_t)((rx.buf[5] << 8) | rx.buf[4]);
//                        int16_t raw_y = (int16_t)((rx.buf[7] << 8) | rx.buf[6]);
//                        
//                        g_jy61p_angle.roll  = raw_r / 32768.0f * 180.0f;
//                        g_jy61p_angle.pitch = raw_p / 32768.0f * 180.0f;
//                        g_jy61p_angle.yaw   = raw_y / 32768.0f * 180.0f;
//                        g_jy61p_angle.updated = 1;
//                    }
//                }
//                rx.state = 0;
//                rx.idx = 0;
//            }
//            break;
//            
//        default:
//            rx.state = 0;
//            rx.idx = 0;
//            break;
//    }
//}

///**
// * @brief 获取最新角度（线程安全，读取后自动清标志）
// * @retval 1: 有新数据
// * @retval 0: 无新数据
// */
//uint8_t JY61P_GetAngle(JY61P_Angle_t *out)
//{
//    if(g_jy61p_angle.updated) {
//        *out = g_jy61p_angle;
//        g_jy61p_angle.updated = 0;
//        return 1;
//    }
//    return 0;
//}

#include "jy61p.h"
#include "string.h"

#define JY61P_HEAD  0x55
#define JY61P_LEN   11

/* 全局数据 */
JY61P_Data_t g_jy61p_data = {0};

/* 内部接收缓冲 */
static uint8_t  rx_buf[JY61P_LEN];
static uint8_t  rx_cnt = 0;

void JY61P_Init(void)
{
    memset(&g_jy61p_data, 0, sizeof(g_jy61p_data));
    memset(rx_buf, 0, sizeof(rx_buf));
    rx_cnt = 0;
}

/**
 * @brief 单字节接收处理，在 HAL_UART_RxCpltCallback 中调用
 */
void JY61P_RxByte(uint8_t byte)
{
    /* 帧头校验：第0字节必须是0x55 */
    if(rx_cnt == 0 && byte != JY61P_HEAD) return;
    
    rx_buf[rx_cnt++] = byte;
    
    /* 收满11字节，解析一帧 */
    if(rx_cnt >= JY61P_LEN)
    {
        rx_cnt = 0;
        
        /* 校验和：前10字节累加和应等于第11字节 */
        uint8_t sum = 0;
        for(uint8_t i = 0; i < 10; i++) sum += rx_buf[i];
        if(sum != rx_buf[10]) return;  // 校验失败，丢弃
        
        /* 根据包类型解析数据 */
        switch(rx_buf[1])
        {
            case 0x51: // 加速度包
                g_jy61p_data.Acc[0] = (short)((rx_buf[3] << 8) | rx_buf[2]) / 32768.0f * 16.0f;
                g_jy61p_data.Acc[1] = (short)((rx_buf[5] << 8) | rx_buf[4]) / 32768.0f * 16.0f;
                g_jy61p_data.Acc[2] = (short)((rx_buf[7] << 8) | rx_buf[6]) / 32768.0f * 16.0f;
                g_jy61p_data.Temp   = (short)((rx_buf[9] << 8) | rx_buf[8]) / 340.0f + 36.53f;
                break;
                
            case 0x52: // 角速度包
                g_jy61p_data.Gyro[0] = (short)((rx_buf[3] << 8) | rx_buf[2]) / 32768.0f * 2000.0f;
                g_jy61p_data.Gyro[1] = (short)((rx_buf[5] << 8) | rx_buf[4]) / 32768.0f * 2000.0f;
                g_jy61p_data.Gyro[2] = (short)((rx_buf[7] << 8) | rx_buf[6]) / 32768.0f * 2000.0f;
                g_jy61p_data.Temp    = (short)((rx_buf[9] << 8) | rx_buf[8]) / 340.0f + 36.53f;
                break;
                
            case 0x53: // 角度包
                g_jy61p_data.Angle[0] = (int16_t)((rx_buf[3] << 8) | rx_buf[2]) / 32768.0f * 180.0f;
                g_jy61p_data.Angle[1] = (int16_t)((rx_buf[5] << 8) | rx_buf[4]) / 32768.0f * 180.0f;
                g_jy61p_data.Angle[2] = (int16_t)((rx_buf[7] << 8) | rx_buf[6]) / 32768.0f * 180.0f;
                g_jy61p_data.Temp     = (int16_t)((rx_buf[9] << 8) | rx_buf[8]) / 340.0f + 36.53f;
                break;
						
        }
    }
}
