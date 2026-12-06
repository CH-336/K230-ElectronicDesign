#include "jy61p.h"

#include <string.h>

#define JY61P_HEAD 0x55U
#define JY61P_LEN  11U

JY61P_Data_t g_jy61p_data;

static uint8_t rx_buf[JY61P_LEN];
static uint8_t rx_count;

static int16_t JY61P_ReadS16(const uint8_t *low_byte)
{
    return (int16_t)(((uint16_t)low_byte[1] << 8) | low_byte[0]);
}

void JY61P_Init(void)
{
    memset(&g_jy61p_data, 0, sizeof(g_jy61p_data));
    memset(rx_buf, 0, sizeof(rx_buf));
    rx_count = 0U;
}

uint8_t JY61P_RxByte(uint8_t byte)
{
    uint8_t frame_type;
    uint8_t index;
    uint8_t sum = 0U;

    if ((rx_count == 0U) && (byte != JY61P_HEAD)) {
        return 0U;
    }
    rx_buf[rx_count++] = byte;
    if (rx_count < JY61P_LEN) {
        return 0U;
    }
    rx_count = 0U;
    for (index = 0U; index < 10U; ++index) {
        sum = (uint8_t)(sum + rx_buf[index]);
    }
    if (sum != rx_buf[10]) {
        return 0U;
    }

    frame_type = rx_buf[1];
    if (frame_type == JY61P_FRAME_ACCELERATION) {
        g_jy61p_data.Acc[0] =
            (float)JY61P_ReadS16(&rx_buf[2]) / 32768.0f * 16.0f;
        g_jy61p_data.Acc[1] =
            (float)JY61P_ReadS16(&rx_buf[4]) / 32768.0f * 16.0f;
        g_jy61p_data.Acc[2] =
            (float)JY61P_ReadS16(&rx_buf[6]) / 32768.0f * 16.0f;
        g_jy61p_data.Temp =
            (float)JY61P_ReadS16(&rx_buf[8]) / 340.0f + 36.53f;
    } else if (frame_type == JY61P_FRAME_GYROSCOPE) {
        g_jy61p_data.Gyro[0] =
            (float)JY61P_ReadS16(&rx_buf[2]) / 32768.0f * 2000.0f;
        g_jy61p_data.Gyro[1] =
            (float)JY61P_ReadS16(&rx_buf[4]) / 32768.0f * 2000.0f;
        g_jy61p_data.Gyro[2] =
            (float)JY61P_ReadS16(&rx_buf[6]) / 32768.0f * 2000.0f;
        g_jy61p_data.Temp =
            (float)JY61P_ReadS16(&rx_buf[8]) / 340.0f + 36.53f;
    } else if (frame_type == JY61P_FRAME_ANGLE) {
        g_jy61p_data.Angle[0] =
            (float)JY61P_ReadS16(&rx_buf[2]) / 32768.0f * 180.0f;
        g_jy61p_data.Angle[1] =
            (float)JY61P_ReadS16(&rx_buf[4]) / 32768.0f * 180.0f;
        g_jy61p_data.Angle[2] =
            (float)JY61P_ReadS16(&rx_buf[6]) / 32768.0f * 180.0f;
        g_jy61p_data.Temp =
            (float)JY61P_ReadS16(&rx_buf[8]) / 340.0f + 36.53f;
    } else {
        return 0U;
    }
    return frame_type;
}
