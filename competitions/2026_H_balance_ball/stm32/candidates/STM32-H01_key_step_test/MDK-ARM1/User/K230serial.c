#include "K230serial.h"
#include "main.h"

uint8_t Protocol_Parse(uint8_t byte, Protocol_Msg_t *msg)
{
    static Parse_State_t state = STATE_WAIT_HEAD1;
    static uint8_t rx_buf[16];
    static uint8_t rx_idx = 0;
    static uint8_t data_len = 0;
    static uint8_t calc_checksum = 0;
    
    switch(state) {
        case STATE_WAIT_HEAD1:
            if(byte == FRAME_HEAD_1) {
                state = STATE_WAIT_HEAD2;
            }
            break;
            
        case STATE_WAIT_HEAD2:
            if(byte == FRAME_HEAD_2) {
                state = STATE_LEN;
                rx_idx = 0;
                calc_checksum = 0;
            } else {
                state = STATE_WAIT_HEAD1;
            }
            break;
            
        case STATE_LEN:
            data_len = byte;
            rx_buf[rx_idx++] = byte;
            calc_checksum += byte;
            state = STATE_TYPE;
            break;
            
        case STATE_TYPE:
            msg->type = byte;
            rx_buf[rx_idx++] = byte;
            calc_checksum += byte;
            state = STATE_DATA;
            break;
            
        case STATE_DATA:
            msg->data[rx_idx - 2] = byte;  // data从索引2开始
            rx_buf[rx_idx++] = byte;
            calc_checksum += byte;
            if(rx_idx >= data_len + 2) {  // 长度+类型+数据收完
                state = STATE_CHECK;
            }
            break;
            
        case STATE_CHECK:
            if(byte == calc_checksum) {
                state = STATE_TAIL1;
            } else {
                state = STATE_WAIT_HEAD1;  // 校验失败，丢弃
            }
            break;
            
        case STATE_TAIL1:
            if(byte == FRAME_TAIL_1) {
                state = STATE_TAIL2;
            } else {
                state = STATE_WAIT_HEAD1;
            }
            break;
            
        case STATE_TAIL2:
            if(byte == FRAME_TAIL_2) {
                // 帧完整接收
                msg->len = data_len;
                state = STATE_WAIT_HEAD1;
                return 1;  // 解析成功
            }
            state = STATE_WAIT_HEAD1;
            break;
    }
    return 0;  // 未完成
}


Protocol_Msg_t rx_msg;
volatile uint8_t detected_color = COLOR_NONE;

// 串口中断回调（每收到1字节）
void K230_RxHandler(uint8_t byte)
{
    if(Protocol_Parse(byte, &rx_msg)) {
        if(rx_msg.type == TYPE_COLOR) {
            detected_color = rx_msg.data[0];
            
            // 根据颜色控制小车
            switch(detected_color) {
                case COLOR_GREEN:
                    // Car_Forward();
                    break;
                case COLOR_RED:
                    // Car_Stop();
                    break;
                case COLOR_BLUE:
                    // Car_Backward();
                    break;
                default:
                    // Car_Stop();
                    break;
            }
        }
    }
}

// 小车控制函数
