/**
  ******************************************************************************
  * @file    ModbusPort.h
  * @brief   nanoMODBUS 移植层（MODBUS RTU 从机）对外接口与配置
  *
  * @details
  *   本文件是 STM32F103（Receive 工程）与 nanoMODBUS 1.24.1 协议栈之间的适配层：
  *     - 协议栈只负责 MODBUS 报文解析、功能码处理、CRC 校验与异常应答组装；
  *     - 本移植层负责 USART1 字节收发、超时管理、寄存器数据区以及从机回调。
  *
  *   【硬件与串口配置前提】
  *     1. USART1：PA9 = TX（AF_PP），PA10 = RX（输入），连接 USB-TTL（交叉接 TX/RX 并共地）
  *        或 RS485 收发器（MAX485 等，此时把 MODBUS_RS485_DE_ENABLE 置 1 并指定 DE/RE 引脚）。
  *     2. USART1 必须配置为 UART_MODE_TX_RX，且与上位机参数一致：
  *          - 标准做法：9600 8E1
  *            注意 STM32F1 的 HAL 中，8 数据位 + 偶校验必须写 WordLength = UART_WORDLENGTH_9B，
  *            若写 8B 则 8 位字长里含 1 位校验，只剩 7 个数据位，会导致通信失败。
  *          - 或 8N2：WordLength = UART_WORDLENGTH_8B、Parity = NONE、StopBits = 2。
  *     3. USART1 全局中断需使能（当前工程已在 HAL_UART_MspInit 中配置，优先级 3）。
  *
  *   【初始化与运行流程】
  *     main():
  *       MX_USART1_UART_Init();          // 完成 USART1 参数配置
  *       ...
  *       SysInit(): ModbusPort_Init();   // 创建从机实例、清零寄存器、启动单字节中断接收
  *     主循环:
  *       ModbusPort_Poll();              // 非阻塞轮询；检测到完整请求后自动处理并应答
  *     USART1 中断:
  *       HAL_UART_RxCpltCallback() -> ModbusPort_HandleRxCplt()   // 收字节入环形缓冲区并重开接收
  *       HAL_UART_ErrorCallback()  -> ModbusPort_HandleError()    // 清错误标志并重开接收
  *
  *   【支持的功能码】
  *     FC03 读保持寄存器（0x0000 起，最多 125 个/帧）
  *     FC04 读输入寄存器
  *     FC06 写单个保持寄存器
  *     FC16 写多个保持寄存器
  *     其余功能码在 nanomodbus_conf.h 中已关闭，收到时由协议栈回异常码 01（非法功能）。
  *
  *   【数据区说明】
  *     Modbus_HoldingRegs[]：保持寄存器，主站可读可写（FC03 / FC06 / FC16）
  *     Modbus_InputRegs[]  ：输入寄存器，主站只读（FC04），应用层写入（如红外数据、传感器值）
  *     地址越界的访问由回调返回异常码 02（非法数据地址）。
  ******************************************************************************
  */

#ifndef MODBUS_PORT_H
#define MODBUS_PORT_H

#include "main.h"
#include "nanomodbus.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 可修改配置 ============================ */

/**
 * @brief MODBUS RTU 从机地址（报文字节 0：unit_id / slave address）
 * @note  不能为 0；0 是 MODBUS 广播地址，从机不应对广播请求回复。
 *        需与上位机（Modbus Poll / Modbus Slave 等）中设置的 Slave ID 保持一致。
 */
#define MODBUS_SLAVE_ADDRESS        0x01U

/**
 * @brief 保持寄存器数量（FC03 读 / FC06 写单个 / FC16 写多个）
 * @note  每个寄存器 16 位，地址范围 0 ~ MODBUS_HOLDING_REG_COUNT-1；
 *        数量增加会增大 BSS 占用（每个寄存器 2 字节）。
 *        当前布局：
 *          [0]     红外接收字符串长度（字节数，0~127）
 *          [1..64] 红外字符串数据，每寄存器 2 个 ASCII 字符（高字节在前）
 *          [65..71] 保留
 */
#define MODBUS_HOLDING_REG_COUNT    128U

/**
 * @brief 输入寄存器数量（FC04 只读）
 * @note  应用层负责把采集到的数据填入 Modbus_InputRegs[]，主站只能读取。
 */
#define MODBUS_INPUT_REG_COUNT      32U

/**
 * @brief RS485 收发器方向控制开关
 * @note  直连 USB-TTL（全双工 TTL 串口）时保持 0；
 *        使用 MAX485 / SP3485 等半双工收发器时改为 1，并把 DE 与 /RE 并联后接到
 *        MODBUS_RS485_DE_PORT/PIN（若 /RE 独立控制，也可把两脚并联使用同一 GPIO）。
 *        移植层在发送前拉高 DE 进入发送态，发送完成（等待 TC）后拉低回接收态。
 *        注意：若启用 RS485，还需要在初始化时保证 DE 默认低电平，否则上电会占住总线。
 */
#define MODBUS_RS485_DE_ENABLE      0
#if MODBUS_RS485_DE_ENABLE
#define MODBUS_RS485_DE_PORT        GPIOA
#define MODBUS_RS485_DE_PIN         GPIO_PIN_8
#endif

/* ============================ 寄存器数据区 ============================ */

/**
 * @brief 保持寄存器数据区（FC03 读、FC06/FC16 写）
 * @note  协议栈已处理网络字节序（大端）与本机 uint16_t 的转换，应用层直接读写数值即可。
 *        主循环与中断上下文均不应在协议栈解析期间（ModbusPort_Poll 内）修改同一元素；
 *        简单应用可在主循环轮询前/后更新，无需额外加锁。
 */
extern uint16_t Modbus_HoldingRegs[MODBUS_HOLDING_REG_COUNT];

/**
 * @brief 输入寄存器数据区（FC04 只读）
 * @note  仅由应用层写入，主站通过 FC04 读取；例如把红外帧字节两两拼接后写入。
 */
extern uint16_t Modbus_InputRegs[MODBUS_INPUT_REG_COUNT];

/* ============================ 接口函数 ============================ */

/**
 * @brief  初始化 MODBUS RTU 从机并启动 USART1 接收
 * @note   调用时机：必须在 MX_USART1_UART_Init() 之后（当前工程在 SysInit() 中调用）。
 *         内部依次完成：
 *           1. 清空接收环形缓冲区与寄存器区；
 *           2. 创建 RTU 平台配置（read/write 回调）；
 *           3. 注册 FC03/04/06/16 从机回调并创建 Server 实例；
 *           4. 设置首字节超时 0ms、帧内字节超时 20ms；
 *           5. 清溢出标志并调用 HAL_UART_Receive_IT 启动单字节中断接收。
 *         若 USART1 尚未配置为 UART_MODE_TX_RX，HAL_UART_Receive_IT 不会产生实际接收中断，
 *         但不会影响原有发送功能；修改 UART 配置后需复位或重新调用本函数。
 * @param  无
 * @retval 无（nanoMODBUS 创建失败时保持未就绪状态，ModbusPort_Poll 直接返回）
 */
void ModbusPort_Init(void);

/**
 * @brief  主循环轮询处理 MODBUS RTU 请求
 * @note   内部调用 nmbs_server_poll()：
 *           - 无请求时：首字节读取超时为 0（非阻塞），立即返回，不拖慢主循环；
 *           - 有请求时：按帧内字节超时（20ms）等待并解析完整帧，校验 CRC 后调用
 *             对应寄存器回调，并通过 modbus_transport_write() 阻塞发送应答；
 *           - 半帧超时、CRC 错误、非法帧等异常：清空接收缓冲区残余字节，重新同步下一帧。
 *         本函数应在主循环中尽可能频繁地调用（当前 main.c 中位于 OLED_Process 之后）。
 * @param  无
 * @retval 无
 */
void ModbusPort_Poll(void);

/**
 * @brief  USART1 接收完成中断钩子（1 字节）
 * @note   由 HAL_UART_RxCpltCallback() 调用（见 UART_Commu.c）。
 *         把 s_rx_byte 压入 256 字节环形缓冲区，并立即重新调用 HAL_UART_Receive_IT
 *         开启下一字节接收。函数运行在 USART1 中断上下文，只做入队与重装，开销极小。
 * @param  huart 触发回调的 UART 句柄；仅处理 USART1，其他实例直接返回
 * @retval 无
 */
void ModbusPort_HandleRxCplt(UART_HandleTypeDef *huart);

/**
 * @brief  USART1 错误中断钩子
 * @note   由 HAL_UART_ErrorCallback() 在 HAL_UART_Abort() 之后调用（见 UART_Commu.c）。
 *         清除 ORE/NE/FE/PE 标志并重新开启单字节中断接收，防止一次帧错误或溢出后
 *         接收状态机停在 READY 之外导致永久收不到数据。
 * @param  huart 触发回调的 UART 句柄；仅处理 USART1
 * @retval 无
 */
void ModbusPort_HandleError(UART_HandleTypeDef *huart);

/**
 * @brief  清空接收环形缓冲区
 * @note   把读指针直接追到写指针，丢弃所有尚未读取的字节。
 *         用于：
 *           - 协议栈检测到异常帧后重新同步；
 *           - 应用层切换波特率/串口参数前手动清空旧数据。
 *         主循环与中断并发时安全：head 由中断更新、tail 由主循环更新，
 *         单字节 16 位访问在 Cortex-M3 上原子，最多丢弃或保留一个临界字节。
 * @param  无
 * @retval 无
 */
void ModbusPort_FlushRx(void);

/**
 * @brief  把一帧红外接收字符串写入保持寄存器区（供主站 FC03 读取）
 * @param  data 字符串数据指针（不含结尾 '\0'）
 * @param  len  字符串有效长度（字节）
 * @note   写入布局：
 *           HoldingRegs[0]     = len（长度）
 *           HoldingRegs[1 + i] = 第 2i 个字符 << 8 | 第 2i+1 个字符
 *                                （末尾不足 2 字节时低字节补 0）
 *           其余数据寄存器清零，避免残留旧帧尾部。
 *         调用时机：Receiver_Process() 收到完整 \r\n 行、提交到 ReceiverBuffer 时调用。
 */
void ModbusPort_SetIRString(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_PORT_H */