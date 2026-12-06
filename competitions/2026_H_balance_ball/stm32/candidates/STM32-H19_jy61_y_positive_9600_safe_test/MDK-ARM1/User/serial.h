#ifndef __SERIAL_H
#define __SERIAL_H

#include "main.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern char BuleSerial_RxPacket[100];
extern uint8_t BuleSerial_RxFlag;

void BuleSerial_Init(void);
void BuleSerial_SendByte(uint8_t Byte);
void BuleSerial_SendArray(uint8_t *Array, uint16_t Length);
void BuleSerial_SendString(char *String);
void BuleSerial_SendNumber(uint32_t Number, uint8_t Length);
void BuleSerial_Printf(char *format, ...);
void BuleSerial_StartRx(void);
uint8_t BuleSerial_GetRxFlag(void);
void BlueSerial_RxHandler(uint8_t byte);

#endif
