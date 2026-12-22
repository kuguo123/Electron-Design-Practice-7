#ifndef MODBUS_PORT_H
#define MODBUS_PORT_H

#include "main.h"
#include "nanomodbus.h"
#include <stdint.h>

/* ===================== 可修改配置 ===================== */

/* MODBUS RTU 从机地址（04 功能码等报文中的 unit_id），不能为 0（0 为广播地址） */
#define MODBUS_SLAVE_ADDRESS        0x01U

/* 保持寄存器（FC03/06/16）与输入寄存器（FC04）数量，用户按需调整 */
#define MODBUS_HOLDING_REG_COUNT    32U
#define MODBUS_INPUT_REG_COUNT      32U

/* RS485 收发器方向控制（直连 USB-TTL 时保持 0；使用 MAX485 等收发器时改为 1 并指定 DE/RE 引脚） */
#define MODBUS_RS485_DE_ENABLE      0
#if MODBUS_RS485_DE_ENABLE
#define MODBUS_RS485_DE_PORT        GPIOA
#define MODBUS_RS485_DE_PIN         GPIO_PIN_8
#endif

/* ===================== 数据区（应用层可直接读写） ===================== */

extern uint16_t Modbus_HoldingRegs[MODBUS_HOLDING_REG_COUNT];
extern uint16_t Modbus_InputRegs[MODBUS_INPUT_REG_COUNT];

/* ===================== 接口函数 ===================== */

/*
 * 初始化 nanoMODBUS 从机并启动 USART1 单字节中断接收。
 * 调用前必须保证 MX_USART1_UART_Init() 已把 USART1 配为 UART_MODE_TX_RX。
 */
void ModbusPort_Init(void);

/*
 * 主循环中反复调用。内部调用 nmbs_server_poll()。
 * 首次字节读取超时设为 0ms（非阻塞），因此无请求时立即返回，不阻塞主循环；
 * 检测到帧头后，等待帧内其余字节最多 MODBUS_BYTE_TIMEOUT_MS（20ms）。
 */
void ModbusPort_Poll(void);

/*
 * USART1 接收完成中断处理钩子：由 HAL_UART_RxCpltCallback 调用。
 * 内部把收到的字节压入 256 字节环形缓冲区，并重新开启下一次单字节中断接收。
 */
void ModbusPort_HandleRxCplt(UART_HandleTypeDef *huart);

/*
 * USART1 错误中断处理钩子：由 HAL_UART_ErrorCallback 在 HAL_UART_Abort() 之后调用，
 * 清除溢出标志并重新开启接收，避免一次帧错误/溢出后永久收不到数据。
 */
void ModbusPort_HandleError(UART_HandleTypeDef *huart);

/* 清空接收环形缓冲区（切换波特率、协议模式或异常恢复时使用） */
void ModbusPort_FlushRx(void);

#endif /* MODBUS_PORT_H */