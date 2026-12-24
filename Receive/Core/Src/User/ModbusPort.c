/**
  ******************************************************************************
  * @file    ModbusPort.c
  * @brief   nanoMODBUS 移植层（MODBUS RTU 从机，USART1）
  *
  * @details
  *   ┌─────────────┐   USART1 RXNE 中断    ┌──────────────────────┐
  *   │  USART1 RX  │ ────────────────────> │ ModbusPort_HandleRxCplt │
  *   └─────────────┘    每字节触发一次      └──────────┬───────────┘
  *                                                     │ rx_push()（中断上下文）
  *                                                     ▼
  *                                      ┌────────────────────────────┐
  *                                      │ s_rx_ring[256] 环形缓冲区   │
  *                                      └──────────┬─────────────────┘
  *                                                 │ rx_pop()（主循环上下文）
  *   ┌─────────────┐   modbus_transport_read()     ▼
  *   │ 主循环        │ ───────────────────> ┌──────────────────┐
  *   │ ModbusPort_Poll│                     │ nmbs_server_poll │
  *   └─────────────┘                        └────────┬─────────┘
  *                                                   │ 解析请求 + 回调寄存器读写
  *                                                   ▼
  *                                      ┌────────────────────────────┐
  *                                      │ modbus_transport_write()    │
  *                                      │ HAL_UART_Transmit 阻塞发送   │
  *                                      └────────────────────────────┘
  *
  *   【并发模型】
  *     - 中断上下文（USART1_IRQHandler）：只调用 rx_push()，写 s_rx_head，不改动其他状态；
  *     - 主循环上下文（ModbusPort_Poll 及其调用的协议栈、寄存器回调）：只调用 rx_pop()/FlushRx()，
  *       写 s_rx_tail；
  *     - 因此 head/tail 均声明为 volatile uint16_t，且 Cortex-M3 上 16 位对齐访问是原子的，
  *       无需关中断做临界区；环形缓冲区采用“留一个空位区分空/满”的经典判据：
  *         空：head == tail
  *         满：(head + 1) & MASK == tail
  *       256 字节容量实际可缓存 255 字节，本工程支持的最大请求（FC16 写 123 个寄存器 = 253 字节）
  *       可完整容纳。
  *
  *   【nanoMODBUS 平台 read/write 约定（见 nanomodbus.h）】
  *     read()/write() 应阻塞直到：
  *       - 读/写满 count 字节；或
  *       - byte_timeout_ms 超时（byte_timeout_ms >= 0）；或
  *       - byte_timeout_ms < 0 表示无限等待。
  *     byte_timeout_ms == 0 时只尝试一次非阻塞操作并立即返回。
  *     返回值为实际读/写字节数；0~count-1 被视为传输超时；<0 被视为传输错误。
  *
  *   【超时策略】
  *     - nmbs_set_read_timeout(&s_modbus, 0)：仅在“等待一帧的首字节”阶段生效，
  *       无请求时 read(..., 0) 立即返回 0，server_poll 识别为“尚未收到首字节”并返回
  *       NMBS_ERROR_NONE，因此主循环不会被空等拖住（非阻塞轮询）。
  *     - nmbs_set_byte_timeout(&s_modbus, 20)：收到帧头后的帧内字节间隔超时；
  *       正常主站一帧内字节连续发送（9600 下 1 字节约 1.04ms），20ms 裕量足够容忍
  *       USB 转串口芯片缓冲延迟，同时避免残帧让主循环长时间卡住。
  *
  *   【串口参数要求】
  *     USART1 必须为 UART_MODE_TX_RX，并与上位机一致（推荐 9600 8E1）。
  *     STM32F1 下 8 数据位 + 偶校验须配置 WordLength = UART_WORDLENGTH_9B + PARITY_EVEN，
  *     否则 HAL 只保留 7 个数据位，通信会失败（详见 ModbusPort.h 文件头说明）。
  ******************************************************************************
  */

#include "ModbusPort.h"
#include "usart.h"
#include <string.h>

/* ============================== 内部配置 ============================== */

/**
 * @brief 接收环形缓冲区大小（字节），必须是 2 的幂
 * @note  协议栈 msg.buf 为 260 字节，但 MODBUS RTU ADU 最大为 256 字节；
 *        本移植层支持的请求帧最大 253 字节（FC16 写 123 个寄存器），
 *        环队留 1 字节空位判满，256 容量可缓存 255 字节，满足需求。
 *        若以后放开更多功能码（例如读写多寄存器 FC23 或文件记录），需同步评估最大值。
 */
#define MODBUS_RX_RING_SIZE      256U

/** 环形下标掩码：利用 2 的幂取模，避免除法/取余指令开销 */
#define MODBUS_RX_RING_MASK      (MODBUS_RX_RING_SIZE - 1U)

/**
 * @brief 帧内相邻字节间隔超时（ms）
 * @note  9600 波特率 1 字节 ≈ 10~11 位 / 9600 ≈ 1.04~1.15ms；
 *        20ms 约等于 17 个字符时间，可容忍 PC 端 USB-TTL 的调度抖动；
 *        仅在已收到首字节后才用于等待后续字节，不影响无请求时的非阻塞轮询。
 *        主站发送完一帧后的静默（≥3.5 字符）由帧长度解析结束后自然完成，不依赖该超时。
 */
#define MODBUS_BYTE_TIMEOUT_MS   20

/* ============================== 内部变量 ============================== */

/** @brief nanoMODBUS 从机实例（占用约 400 字节 BSS，含 260 字节报文缓冲与回调配置） */
static nmbs_t s_modbus;

/** @brief 从机实例是否创建成功；未就绪时 ModbusPort_Poll 直接返回，避免空指针访问 */
static bool s_modbus_ready = false;

/** @brief 接收环形缓冲区：中断写、主循环读 */
static uint8_t s_rx_ring[MODBUS_RX_RING_SIZE];

/** @brief 环形缓冲区写下标（仅由 USART1 接收中断修改） */
static volatile uint16_t s_rx_head = 0U;

/** @brief 环形缓冲区读下标（仅由主循环上下文修改） */
static volatile uint16_t s_rx_tail = 0U;

/** @brief HAL_UART_Receive_IT 的单字节接收缓存（中断写入，ModbusPort_HandleRxCplt 读取并入队） */
static uint8_t s_rx_byte = 0U;

/**
 * @brief 保持寄存器数据区（FC03 读 / FC06 写单个 / FC16 写多个）
 * @note  定义于 ModbusPort.h 中 extern 声明，BSS 初始值为 0。
 */
uint16_t Modbus_HoldingRegs[MODBUS_HOLDING_REG_COUNT];

/**
 * @brief 输入寄存器数据区（FC04 只读）
 * @note  应用层写入后由主站读取；BSS 初始值为 0。
 */
uint16_t Modbus_InputRegs[MODBUS_INPUT_REG_COUNT];

/* ============================== 环形缓冲区操作 ============================== */

/**
 * @brief  向环形缓冲区压入一个字节（中断上下文调用）
 * @param  byte 待入队的接收字节
 * @note   判满：next == s_rx_tail 表示再写就会覆盖未读数据，此时直接丢弃新字节。
 *         丢弃策略比覆盖旧数据更安全：保证协议栈永远解析按序到达的完整前缀，
 *         由上层超时/CRC 机制丢弃坏帧并重新同步。
 *         本函数不加临界区：s_rx_head 只有本函数修改，s_rx_tail 由主循环读取，
 *         对 tail 的读取是单次 16 位原子读，不存在撕裂。
 */
static void rx_push(uint8_t byte)
{
  uint16_t next = (uint16_t)((s_rx_head + 1U) & MODBUS_RX_RING_MASK);
  if (next != s_rx_tail)          /* 缓冲区未满 */
  {
    s_rx_ring[s_rx_head] = byte;
    s_rx_head = next;             /* 更新写指针放在写数据之后，保证可见顺序 */
  }
  /* 缓冲区已满：丢弃该字节；后续由 ModbusPort_Poll 在出错时 FlushRx 重新同步 */
}

/**
 * @brief  从环形缓冲区弹出一个字节（主循环上下文调用）
 * @param  byte 输出参数，非空
 * @retval true  成功取出一个字节
 * @retval false 缓冲区为空
 * @note   只修改 s_rx_tail；s_rx_head 由中断更新，单次 16 位读取原子。
 */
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
  /* 把读指针直接追到写指针，逻辑上丢弃所有未读字节。
   * 若中断恰好在读取 head 之后又压入新字节，tail 会同步到新 head，
   * 即最多多丢弃临界时刻的一个字节，对帧重同步是安全且可接受的。 */
  s_rx_tail = s_rx_head;
}

/* ============================== nanoMODBUS 平台读写回调 ============================== */

/**
 * @brief  MODBUS RTU 传输层读取函数（注册到 nmbs_platform_conf.read）
 *
 * @param  buf             目的缓冲区（由协议栈提供，至少 count 字节）
 * @param  count           请求读取的字节数（协议栈按功能码/长度字段精确计算）
 * @param  byte_timeout_ms 字节超时：
 *                           == 0：非阻塞，把环形缓冲区中已有字节读走后立即返回；
 *                           >  0：等待直到收满 count 字节，或连续未收到新字节超过该毫秒数；
 *                           <  0：无限等待（本工程未使用）。
 * @param  arg             平台自定义参数（本移植层未使用，固定为 NULL）
 * @retval >= 0 实际读取到的字节数（0 ~ count-1 时协议栈按超时处理）
 * @retval < 0  传输错误（本函数不会返回负值，读空即返回 0）
 *
 * @note   计时方式：每次成功收到一个字节就重置 start，因此 byte_timeout_ms 约束的是
 *         “相邻两个字节之间的最大间隔”，而不是整帧总时间；符合 MODBUS RTU 帧内字节
 *         连续到达的特点，避免长帧（如 253 字节请求）被单一总超时误判。
 *         使用 HAL_GetTick() 无符号差值判断超时，可自动跨越 32 位毫秒计数器回绕。
 *         主循环调用期间若发生 1ms SysTick 中断不会影响本函数（HAL_GetTick 依赖 SysTick）。
 */
static int32_t modbus_transport_read(uint8_t *buf, uint16_t count,
                                     int32_t byte_timeout_ms, void *arg)
{
  (void)arg;
  uint16_t got = 0U;                 /* 已读字节数 */
  uint32_t start = HAL_GetTick();    /* 本轮等待起始时刻（等待下一个字节） */

  while (got < count)
  {
    if (rx_pop(&buf[got]))
    {
      got++;
      start = HAL_GetTick();         /* 收到字节：重置字节间超时计时 */
      continue;
    }

    /* 非阻塞调用（协议栈 flush 或首字节轮询）：有多少拿多少，立即返回 */
    if (byte_timeout_ms == 0)
      break;

    /* 有限超时：超过 byte_timeout_ms 未收到下一字节则结束等待，返回已读数量 */
    if (byte_timeout_ms > 0 &&
        ((uint32_t)(HAL_GetTick() - start) >= (uint32_t)byte_timeout_ms))
      break;

    /* byte_timeout_ms < 0：无限等待，继续循环 */
  }

  return (int32_t)got;
}

/**
 * @brief  MODBUS RTU 传输层发送函数（注册到 nmbs_platform_conf.write）
 *
 * @param  buf             待发送数据（协议栈报文缓冲，已含地址、功能码、数据与 CRC）
 * @param  count           待发送字节数
 * @param  byte_timeout_ms 协议栈传入的字节超时（本函数忽略，改用按波特率计算的整帧超时）
 * @param  arg             平台自定义参数（未使用）
 * @retval >= 0 实际发送字节数（成功时等于 count）
 * @retval -1  发送失败（HAL_UART_Transmit 返回 HAL_TIMEOUT / HAL_BUSY / HAL_ERROR）
 *
 * @note   一帧总发送时间 ≈ count × 11bit / baud（8E1/8N2 每字符 11 位），这里按 12 位/字节
 *         再额外加 20ms 裕量计算 HAL_UART_Transmit 的整帧超时：
 *           9600 波特率下 253 字节 → 253×12000/9600 + 20 ≈ 337ms；
 *           115200 波特率下 8 字节 → ≈ 21ms。
 *         HAL_UART_Transmit 内部为轮询发送，返回前会等待 TC（Transmission Complete），
 *         因此可以确保最后一字节的停止位完全移出后才返回（RS485 DE 释放时机正确）。
 *
 *         【注意】本函数是阻塞发送，执行期间主循环暂停，但 USART1 接收中断仍可工作；
 *         发送期间若主站立刻回发数据，接收中断会把字节存入环形缓冲区，不会丢失。
 *         本工程已停用 UART_Commu.c 的文本自动转发，避免其 HAL_UART_Transmit_IT
 *         与这里的阻塞发送同时占用同一个 huart1（HAL 会返回 HAL_BUSY）。
 */
static int32_t modbus_transport_write(const uint8_t *buf, uint16_t count,
                                      int32_t byte_timeout_ms, void *arg)
{
  (void)byte_timeout_ms;
  (void)arg;

  /* 从 UART 句柄读取当前实际波特率；未初始化/异常时退回 9600，保证超时计算不除零 */
  uint32_t baud = huart1.Init.BaudRate;
  if (baud == 0U)
    baud = 9600U;

  /* 按 12 位/字符（11 位 + 余量）换算整帧发送时间（ms），再留 20ms 调度裕量 */
  uint32_t timeout_ms = ((uint32_t)count * 12000U) / baud + 20U;

#if MODBUS_RS485_DE_ENABLE
  /* 半双工 RS485：发送前把 DE/RE 拉高，使收发器进入发送方向（DI -> A/B） */
  HAL_GPIO_WritePin(MODBUS_RS485_DE_PORT, MODBUS_RS485_DE_PIN, GPIO_PIN_SET);
#endif

  /* 阻塞发送，等待 TC 后返回；强制转换去掉 const 是 HAL 接口签名要求，函数不会修改数据 */
  HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, (uint8_t *)buf, count, timeout_ms);

#if MODBUS_RS485_DE_ENABLE
  /* 发送完成（含最后一字节停止位）后切回接收方向（A/B -> RO） */
  HAL_GPIO_WritePin(MODBUS_RS485_DE_PORT, MODBUS_RS485_DE_PIN, GPIO_PIN_RESET);
#endif

  if (status != HAL_OK)
    return -1;                      /* 发送超时/忙/错误：协议栈将返回 NMBS_ERROR_TRANSPORT */

  return (int32_t)count;            /* 必须返回 count，否则协议栈按超时/传输错误处理 */
}

/* ============================== 从机寄存器回调 ============================== */

/**
 * @brief  FC03 读保持寄存器回调（address ~ address+quantity-1）
 * @param  address       起始寄存器地址（从 0 开始）
 * @param  quantity      读取数量（协议栈已限制 1~125）
 * @param  registers_out 输出数组，由协议栈提供，需填入 quantity 个 uint16_t
 * @param  unit_id       请求方 RTU 地址（本工程单从机，不区分）
 * @param  arg           nmbs_callbacks.arg（未使用）
 * @retval NMBS_ERROR_NONE 成功；NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS 表示地址/数量越界
 * @note   边界检查同时防止 address 接近 65535 时 address+quantity 溢出：
 *         先判断 address >= COUNT，再判断 quantity > COUNT - address（无符号减法安全）。
 */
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

/**
 * @brief  FC04 读输入寄存器回调
 * @param  address       起始寄存器地址
 * @param  quantity      读取数量（1~125）
 * @param  registers_out 输出数组
 * @param  unit_id       请求方 RTU 地址（未使用）
 * @param  arg           未使用
 * @retval NMBS_ERROR_NONE 成功；NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS 越界
 * @note   输入寄存器只读，主站不能通过 FC06/FC16 写入；由应用层更新 Modbus_InputRegs。
 */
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

/**
 * @brief  FC06 写单个保持寄存器回调
 * @param  address 目标寄存器地址
 * @param  value   要写入的 16 位值（协议栈已把报文大端转换成主机序）
 * @param  unit_id 请求方 RTU 地址（未使用）
 * @param  arg     未使用
 * @retval NMBS_ERROR_NONE 成功；NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS 地址越界
 * @note   回调返回成功时协议栈会自动回显原请求（地址 + 值 + CRC）。
 */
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

/**
 * @brief  FC16 写多个保持寄存器回调
 * @param  address   起始寄存器地址
 * @param  quantity  写入数量（1~123）
 * @param  registers 待写入数组（主机序，由协议栈从报文转换而来）
 * @param  unit_id   请求方 RTU 地址（未使用）
 * @param  arg       未使用
 * @retval NMBS_ERROR_NONE 成功；NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS 地址/数量越界
 * @note   先整体检查范围再写入，越界时返回异常码 2，不产生部分写入。
 */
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

/**
 * @brief 把红外接收字符串打包写入保持寄存器区（主站用 FC03 读取）
 * @param data 字符串数据（不要求以 '\0' 结尾）
 * @param len  有效字符数
 * @note  布局见 ModbusPort.h 声明处注释：
 *          HoldingRegs[0] = len
 *          HoldingRegs[1..] = 每寄存器两字节 ASCII，高字节在前，低字节在后
 *        字符串最大长度受 (MODBUS_HOLDING_REG_COUNT - 1) * 2 限制；
 *        超出部分截断并同步更新长度字段，保证主站按寄存器内容取到的字节数一致。
 */
void ModbusPort_SetIRString(const uint8_t *data, uint16_t len)
{
  if (data == NULL)
    len = 0U;

  /* 最多可存放 (寄存器数量 - 1) 个数据寄存器 × 2 字节 */
  const uint16_t max_len = (uint16_t)((MODBUS_HOLDING_REG_COUNT - 1U) * 2U);
  if (len > max_len)
    len = max_len;

  Modbus_HoldingRegs[0] = len;

  /* 每 2 个字符打包进 1 个保持寄存器（Modbus 寄存器 16 位，网络字节序由协议栈处理） */
  uint16_t used_regs = (uint16_t)((len + 1U) / 2U);
  for (uint16_t i = 0U; i < used_regs; i++)
  {
    uint16_t hi = data[2U * i];
    uint16_t lo = (uint16_t)((2U * i + 1U) < len ? data[2U * i + 1U] : 0U);
    Modbus_HoldingRegs[1U + i] = (uint16_t)((hi << 8) | lo);
  }

  /* 清零上一帧遗留的数据寄存器，避免主站读到旧内容 */
  for (uint16_t i = used_regs; i < (uint16_t)(MODBUS_HOLDING_REG_COUNT - 1U); i++)
    Modbus_HoldingRegs[1U + i] = 0U;
}

/* ============================== 对外接口实现 ============================== */

/**
 * @brief 初始化 MODBUS RTU 从机并启动串口接收
 * @note   步骤与注意事项：
 *           1. 复位软件状态：清空环形缓冲区、寄存器区、就绪标志；
 *           2. 填充平台配置：
 *                transport = NMBS_TRANSPORT_RTU（RTU 模式，带 CRC16 与地址过滤）
 *                read/write 指向本文件的传输层函数
 *                crc_calc/flush 由 nmbs_platform_conf_create() 填入默认实现
 *                  （默认 CRC16 多项式 0xA001、初值 0xFFFF；flush 用 read(...,0) 清缓冲）
 *           3. 只注册 FC03/04/06/16 四个回调，其余回调保持 NULL；
 *              未注册的功能码在库内会回复异常码 01（非法功能）；
 *           4. nmbs_server_create 的 address_rtu 不能为 0（库会返回参数错误）；
 *           5. 超时配置：
 *                read_timeout_ms = 0  → 首字节等待非阻塞，适配裸机主循环；
 *                byte_timeout_ms = 20 → 帧内字节间隔超时，防止残帧卡死主循环；
 *           6. 启动接收：先清 ORE（溢出）标志，再启动 1 字节中断接收。
 *              若 UART 仍为 TX-only，接收中断不会触发，但初始化也不会报错/死机。
 *
 * @param  无
 * @retval 无
 */
void ModbusPort_Init(void)
{
  nmbs_platform_conf platform_conf;
  nmbs_callbacks callbacks;

  /* 软件状态复位 */
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_modbus_ready = false;
  memset(Modbus_HoldingRegs, 0, sizeof(Modbus_HoldingRegs));
  memset(Modbus_InputRegs, 0, sizeof(Modbus_InputRegs));

  /* 平台配置：必须调用 nmbs_platform_conf_create() 写入 initialized 魔数并填默认 CRC/flush */
  nmbs_platform_conf_create(&platform_conf);
  platform_conf.transport = NMBS_TRANSPORT_RTU;
  platform_conf.read = modbus_transport_read;
  platform_conf.write = modbus_transport_write;
  platform_conf.arg = NULL;         /* 本移植层不需要额外上下文 */

  /* 回调配置：必须调用 nmbs_callbacks_create() 清零并写入 initialized 魔数 */
  nmbs_callbacks_create(&callbacks);
  callbacks.read_holding_registers = read_holding_registers;
  callbacks.read_input_registers = read_input_registers;
  callbacks.write_single_register = write_single_register;
  callbacks.write_multiple_registers = write_multiple_registers;

  /* 创建从机实例：失败（地址为 0、平台配置无效等）时直接返回，保持未就绪状态 */
  if (nmbs_server_create(&s_modbus, MODBUS_SLAVE_ADDRESS, &platform_conf, &callbacks) != NMBS_ERROR_NONE)
    return;

  s_modbus_ready = true;

  /* 首字节超时=0：无请求时 server_poll 立即返回，不阻塞主循环；
   * 帧内字节间隔超时=20ms：防止残帧把主循环卡死。 */
  nmbs_set_read_timeout(&s_modbus, 0);
  nmbs_set_byte_timeout(&s_modbus, MODBUS_BYTE_TIMEOUT_MS);

  /* 清除可能的溢出标志并开启第一次单字节接收中断 */
  __HAL_UART_CLEAR_OREFLAG(&huart1);
  HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);
}

/**
 * @brief 主循环轮询：解析一帧请求并在需要时发送应答
 * @note   内部行为：
 *           - 未初始化成功（s_modbus_ready == false）直接返回；
 *           - nmbs_server_poll() 无请求返回 NMBS_ERROR_NONE，
 *             广播帧（地址 0）、地址不匹配帧也会被正常消费并返回 NONE（不回复）；
 *           - 返回其他错误（半帧超时、CRC 错误、非法帧等）时清空环形缓冲区，
 *             避免残余字节使下一次轮询错位；协议栈内部对部分错误也会主动 flush，
 *             这里再清一次是双保险，代价可忽略（只改一个下标）。
 * @param  无
 * @retval 无
 */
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

/**
 * @brief USART1 接收完成回调（每个字节触发一次）
 * @param huart 触发回调的 UART 句柄
 * @note  由 UART_Commu.c 的 HAL_UART_RxCpltCallback() 转发调用。
 *        执行流程：
 *          1. 校验实例为 USART1，避免误处理其他 UART；
 *          2. 把 HAL 写入 s_rx_byte 的字节压入环形缓冲区；
 *          3. 重新调用 HAL_UART_Receive_IT 开启下一字节接收。
 *        必须在读取/入队 s_rx_byte 之后再重装接收，否则 HAL 可能立刻用新字节覆盖；
 *        重装调用在中断上下文中是 HAL 支持的标准用法。
 *        注意：不能改为 HAL_UART_Receive_IT(huart, &s_rx_byte, 1) 之外的缓冲指针，
 *        因为本回调固定读取模块内的 s_rx_byte。
 * @retval 无
 */
void ModbusPort_HandleRxCplt(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
    return;

  rx_push(s_rx_byte);

  /* 重新开启下一字节中断接收 */
  HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
}

/**
 * @brief USART1 错误回调：清标志并恢复接收
 * @param huart 触发回调的 UART 句柄
 * @note  由 UART_Commu.c 的 HAL_UART_ErrorCallback() 在 HAL_UART_Abort() 之后调用。
 *        处理步骤：
 *          1. 只处理 USART1；
 *          2. 依次清除 ORE（溢出）/NE（噪声）/FE（帧格式）/PE（校验）标志：
 *             F1 上这些标志在 SR 中置位后需通过“读 SR 再读 DR”序列清除，
 *             __HAL_UART_CLEAR_xxxFLAG 宏已封装该序列；
 *          3. HAL_UART_Abort() 已把 RxState 复位为 READY，这里重新开启单字节中断接收。
 *        若不恢复接收，一次校验错误/溢出就会让 RxState 停在非 READY 状态或 RXNEIE
 *        未重新使能，之后永远收不到数据。
 * @retval 无
 */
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