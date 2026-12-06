#ifndef __K230SERIAL_H
#define __K230SERIAL_H

#include <stdint.h>

#define FRAME_HEAD_1    0xAA
#define FRAME_HEAD_2    0x55
#define FRAME_TAIL_1    0x0D
#define FRAME_TAIL_2    0x0A

#define TYPE_COLOR      0x01
#define TYPE_POSITION   0x02
#define TYPE_TRACK      0x03

// 颜色定义
#define COLOR_NONE      0
#define COLOR_GREEN     1
#define COLOR_RED       2
#define COLOR_BLUE      3

typedef struct {
    uint8_t type;
    uint8_t data[8];    // 最大8字节数据
    uint8_t len;
} Protocol_Msg_t;

// 解析状态机
typedef enum {
    STATE_WAIT_HEAD1,
    STATE_WAIT_HEAD2,
    STATE_LEN,
    STATE_TYPE,
    STATE_DATA,
    STATE_CHECK,
    STATE_TAIL1,
    STATE_TAIL2
} Parse_State_t;

uint8_t Protocol_Parse(uint8_t byte, Protocol_Msg_t *msg);
uint8_t Protocol_Verify(uint8_t *data, uint8_t len, uint8_t checksum);
void K230_RxHandler(uint8_t byte);

#endif
