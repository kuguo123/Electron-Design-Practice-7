#ifndef USERINTERFACE_H
#define USERINTERFACE_H

#include "main.h"
#include "UART_Commu.h"
#include "oled.h"
#include "Button.h"

#define NEC_BUFFER_LENGTH   128
#define OLED_COLS           21      //每行最多显示 21 个 ASCII 字符
#define OLED_ROWS           8       //最多 8 行

void SysInit(void);
void Receiver_Process(void);
void GPIO_Process(void);
void OLED_Process(void);
void UART_Process(void);
void OLED_SplitString(const char *str, uint16_t n);

#endif  /*USERINTERFACE_H*/