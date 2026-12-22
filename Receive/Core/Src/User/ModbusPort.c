#include "ModbusPort.h"
#include "usart.h"
#include <string.h>

/* 接收环形缓冲区大小必须是 2 的幂，且 ≥ 256（nanoMODBUS 最大 ADU 为 260 字节，
 * 这里采用 256 字节单帧缓冲；MODBUS RTU 请求帧最大 256 字节，足够容纳本工程支持的请求）。
 * 如后续支持 125 寄存器读取（响应 255 字节），256 已可容纳。 */
#define MODBUS_RX_RING_SIZE      256U
#define MODBUS_RX_RING_MASK      (MODBUS_RX_RING_SIZE - 1U)

/* 帧内相邻字节间隔超时（ms）。9600 波特率 1 字节约 1.04ms，20ms 可容忍 USB 转串口延迟；
 * 若主站严格按标准（3.5 字符约 4ms）发送，此值不影响正常帧。 */
#define MODBUS_BYTE_TIMEOUT_MS   20

static nmbs_t s_modbus;
static bool s_modbus_ready = false;

static uint8_t s_rx_ring[MODBUS_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0U;   /* ISR 写 */
static volatile uint16_t s_rx_tail = 0U;   /* 主循环读 */
static uint8_t s_rx_byte = 0U;             /* HAL 单字节接收缓存 */

uint16_t Modbus_HoldingRegs[MODBUS_HOLDING_REG_COUNT];
uint16_t Modbus_InputRegs[MODBUS_INPUT_REG_COUNT];

/* ---------------- 环形缓冲区 ---------------- */

static void rx_push(uint8_t byte)
{
  uint16_t next = (uint16_t)((s_rx_head + 1U) & MODBUS_RX_RING_MASK);
  if (next != s_rx_tail)          /* 满则丢弃新字节，防止覆盖未处理数据 */
  {
    s_rx_ring[s_rx_head] = byte;
    s_rx_head = next;
  }
}

static bool rx_pop(uint8_t *byte)
{
  if (s_rx_tail == s_rx_head)
    return false;

  *byte = s_rx_ring[s_rx_tail];
  s_rx_tail = (uint16_t)((s_rx_tail + 1U) & MODBUS_RX_RING_MASK);
  return true;
}

void ModbusPort_FlushRx(void)
{
  s_rx_tail = s_rx_head;
}

/* ---------------- nanoMODBUS 平台读写接口 ---------------- */

/*
 * 读取 count 个字节：
 *   byte_timeout_ms == 0 : 非阻塞，读走当前缓冲区中已有字节后立即返回；
 *   byte_timeout_ms >  0 : 等待直到收满 count 字节或相邻字节等待超时；
 *   byte_timeout_ms <  0 : 无限等待。
 * 返回实际读取的字节数（0 ~ count-1 表示超时，<0 表示传输错误）。
 */
static int32_t modbus_transport_read(uint8_t *buf, uint16_t count,
                                     int32_t byte_timeout_ms, void *arg)
{
  (void)arg;
  uint16_t got = 0U;
  uint32_t start = HAL_GetTick();

  while (got < count)
  {
    if (rx_pop(&buf[got]))
    {
      got++;
      start = HAL_GetTick();      /* 收到一个字节后重新计时字节间隔 */
      continue;
    }

    if (byte_timeout_ms == 0)
      break;

    if (byte_timeout_ms > 0 &&
        ((uint32_t)(HAL_GetTick() - start) >= (uint32_t)byte_timeout_ms))
      break;
  }

  return (int32_t)got;
}

/*
 * 发送 count 个字节：使用阻塞发送，按当前波特率计算足够的总超时。
 * 返回实际发送的字节数，失败返回 -1。
 */
static int32_t modbus_transport_write(const uint8_t *buf, uint16_t count,
                                      int32_t byte_timeout_ms, void *arg)
{
  (void)byte_timeout_ms;
  (void)arg;

  uint32_t baud = huart1.Init.BaudRate;
  if (baud == 0U)
    baud = 9600U;

  /* 1 帧 11 位（1 起始 + 8 数据 + 奇偶校验/第二停止位），按 12 位留余量，再加 20ms 裕量 */
  uint32_t timeout_ms = ((uint32_t)count * 12000U) / baud + 20U;

#if MODBUS_RS485_DE_ENABLE
  HAL_GPIO_WritePin(MODBUS_RS485_DE_PORT, MODBUS_RS485_DE_PIN, GPIO_PIN_SET);
#endif

  /* HAL_UART_Transmit 结束前会等待 TC（发送完成），可保证最后一字节移位完成后才释放总线 */
  HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, (uint8_t *)buf, count, timeout_ms);

#if MODBUS_RS485_DE_ENABLE
  HAL_GPIO_WritePin(MODBUS_RS485_DE_PORT, MODBUS_RS485_DE_PIN, GPIO_PIN_RESET);
#endif

  if (status != HAL_OK)
    return -1;

  return (int32_t)count;
}

/* ---------------- 从机寄存器回调 ---------------- */

static nmbs_error read_holding_registers(uint16_t address, uint16_t quantity,
                                         uint16_t *registers_out, uint8_t unit_id, void *arg)
{
  (void)unit_id;
  (void)arg;

  if (address >= MODBUS_HOLDING_REG_COUNT ||
      quantity > (uint16_t)(MODBUS_HOLDING_REG_COUNT - address))
    return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

  memcpy(registers_out, &Modbus_HoldingRegs[address], (size_t)quantity * sizeof(uint16_t));
  return NMBS_ERROR_NONE;
}

static nmbs_error read_input_registers(uint16_t address, uint16_t quantity,
                                       uint16_t *registers_out, uint8_t unit_id, void *arg)
{
  (void)unit_id;
  (void)arg;

  if (address >= MODBUS_INPUT_REG_COUNT ||
      quantity > (uint16_t)(MODBUS_INPUT_REG_COUNT - address))
    return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

  memcpy(registers_out, &Modbus_InputRegs[address], (size_t)quantity * sizeof(uint16_t));
  return NMBS_ERROR_NONE;
}

static nmbs_error write_single_register(uint16_t address, uint16_t value,
                                        uint8_t unit_id, void *arg)
{
  (void)unit_id;
  (void)arg;

  if (address >= MODBUS_HOLDING_REG_COUNT)
    return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

  Modbus_HoldingRegs[address] = value;
  return NMBS_ERROR_NONE;
}

static nmbs_error write_multiple_registers(uint16_t address, uint16_t quantity,
                                           const uint16_t *registers,
                                           uint8_t unit_id, void *arg)
{
  (void)unit_id;
  (void)arg;

  if (address >= MODBUS_HOLDING_REG_COUNT ||
      quantity > (uint16_t)(MODBUS_HOLDING_REG_COUNT - address))
    return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

  for (uint16_t i = 0U; i < quantity; i++)
    Modbus_HoldingRegs[address + i] = registers[i];

  return NMBS_ERROR_NONE;
}

/* ---------------- 对外接口 ---------------- */

void ModbusPort_Init(void)
{
  nmbs_platform_conf platform_conf;
  nmbs_callbacks callbacks;

  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_modbus_ready = false;
  memset(Modbus_HoldingRegs, 0, sizeof(Modbus_HoldingRegs));
  memset(Modbus_InputRegs, 0, sizeof(Modbus_InputRegs));

  nmbs_platform_conf_create(&platform_conf);
  platform_conf.transport = NMBS_TRANSPORT_RTU;
  platform_conf.read = modbus_transport_read;
  platform_conf.write = modbus_transport_write;
  platform_conf.arg = NULL;

  nmbs_callbacks_create(&callbacks);
  callbacks.read_holding_registers = read_holding_registers;
  callbacks.read_input_registers = read_input_registers;
  callbacks.write_single_register = write_single_register;
  callbacks.write_multiple_registers = write_multiple_registers;

  if (nmbs_server_create(&s_modbus, MODBUS_SLAVE_ADDRESS, &platform_conf, &callbacks) != NMBS_ERROR_NONE)
    return;

  s_modbus_ready = true;

  /* 首字节超时=0：无请求时 server_poll 立即返回，不阻塞主循环；
   * 帧内字节间隔超时=20ms：防止残帧把主循环卡死。 */
  nmbs_set_read_timeout(&s_modbus, 0);
  nmbs_set_byte_timeout(&s_modbus, MODBUS_BYTE_TIMEOUT_MS);

  __HAL_UART_CLEAR_OREFLAG(&huart1);
  HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);
}

void ModbusPort_Poll(void)
{
  if (!s_modbus_ready)
    return;

  nmbs_error err = nmbs_server_poll(&s_modbus);

  if (err != NMBS_ERROR_NONE)
  {
    /* 半帧超时、CRC 错误或非法帧后清空接收缓冲区，丢弃残余字节重新同步。
     * 注意：广播帧或地址不匹配的帧在库内会正常返回 NMBS_ERROR_NONE，不在此清空。 */
    ModbusPort_FlushRx();
  }
}

void ModbusPort_HandleRxCplt(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
    return;

  rx_push(s_rx_byte);

  /* 重新开启下一字节中断接收（必须先取走 s_rx_byte，再调用 Receive_IT） */
  HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
}

void ModbusPort_HandleError(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
    return;

  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);

  /* 错误回调中若执行过 HAL_UART_Abort()，RxState 已回到 READY，这里重新开启接收 */
  HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
}