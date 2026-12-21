#ifndef UART_COMMU_H
#define UART_COMMU_H

#include "main.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdint.h>

#define TX_BUF_SIZE 256
#define RX_BUF_SIZE 128
#define TX_QUEUE_DEPTH 6 // 队列深度（可缓存 5 包）

typedef struct {
  uint8_t data[TX_BUF_SIZE];  //数据
  uint16_t len;                //有效字节数
} UART_TxNode_TypeDef; // 发送队列

extern uint8_t UART_DataReady, UART_RXOverFlow;
extern uint8_t UART_RXBuffer[128];

void UART_RXInit();
void UART_SendValue(const char str[], uint16_t value);
void UART_SendMessage(uint8_t *str, uint8_t len);
void UART_SendMessage_Param(const char *format, ...);
// 261217 中断/回调可调用的可重入版本（缓冲区在栈上，约多占 256B 栈）
void UART_SendValue_ISR(const char str[], uint16_t value);
void UART_SendMessage_ISR(uint8_t *str, uint8_t len);
void UART_SendMessage_Param_ISR(const char *format, ...);
void UART_DeleteRXBuffer();
uint8_t UART_TxFree(void);   //261030 当前发送队列剩余可入队包数（含队尾哨兵位约束）

#endif