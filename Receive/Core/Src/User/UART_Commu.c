#include "UART_Commu.h"

// 发送
static UART_TxNode_TypeDef tx_queue[TX_QUEUE_DEPTH];
static uint8_t tx_head = 0;   // 队头队列下标（取）
static uint8_t tx_tail = 0;   // 队尾队列下标（存）
static uint8_t tx_busy = 0;   // 硬件是否正在发送

// 接收
uint8_t UART_RXBuffer[RX_BUF_SIZE];
static uint8_t UART_RX[1];                   // HAL 单字节缓存
static uint16_t UART_RX_Idx = 0;
uint8_t UART_DataReady = 0;   // 主循环检测此标志
uint8_t UART_RXOverFlow = 0;  // 缓冲区溢出！
static uint8_t is_r = 0;      // 辅助处理 \r\n

// 尝试从队列取一包发送
static void UART_SendNextFromQueue(void)
{
  if (tx_busy)
    return; // 硬件忙

  if (tx_head == tx_tail)
  {
    // 队列空，无事可做
    return;
  }

  UART_TxNode_TypeDef *p_node = &tx_queue[tx_head];
  if (HAL_UART_Transmit_IT(&huart1, p_node->data, p_node->len) == HAL_OK)
  {
    tx_busy = 1;
    tx_head = (tx_head + 1) % TX_QUEUE_DEPTH;
  }
  else
  {
    // 启动失败，强制复位
    HAL_UART_Abort(&huart1);
    tx_busy = 0;
  }
}

/*
初始状态（空）
text
tx_queue[0]: [                        ]
tx_queue[1]: [                        ]
tx_queue[2]: [                        ]
tx_queue[3]: [                        ]
tx_head = 0,  tx_tail = 0

入队3包：A(3字节)、B(5字节)、C(2字节)
tx_queue[0]: [A A A ...] len=3    ← tx_head 指向这里（即将发送）
tx_queue[1]: [B B B B B ...] len=5
tx_queue[2]: [C C ...] len=2
tx_queue[3]: [                        ]  ← tx_tail 指向这里（下一个空位）
tx_head = 0,  tx_tail = 3
此时 (tx_tail + 1) % 4 = 0 == tx_head，队列已满（实际只能存3包），直接丢包

发送完A，回调推进
tx_queue[0]: [                        ]  ← 已发送完，可复用
tx_queue[1]: [B B B B B ...] len=5    ← tx_head 现在指向这里
tx_queue[2]: [C C ...] len=2
tx_queue[3]: [                        ]  ← tx_tail
tx_head = 1,  tx_tail = 3

此时入队D，绕回到节点0
tx_queue[0]: [D D D D ...] len=4      ← tx_tail 现在指向这里
tx_queue[1]: [B B B B B ...] len=5    ← tx_head
tx_queue[2]: [C C ...] len=2
tx_queue[3]: [                        ]
tx_head = 1,  tx_tail = 0
*/

// 入队函数
static void UART_Enqueue(const uint8_t *data, uint16_t len)
{
  if (len == 0 || len > TX_BUF_SIZE)
    return;

  // 检查队列是否已满
  uint8_t next_tail = (tx_tail + 1) % (TX_QUEUE_DEPTH); //缓冲区共TX_QUEUE_DEPTH个包，0-TX_QUEUE_DEPTH循环
  if (next_tail == tx_head)
  {
    // 队列满，丢弃新包
    return;
  }

  // 复制数据
  memcpy(tx_queue[tx_tail].data, data, len);
  tx_queue[tx_tail].len = len;
  tx_tail = next_tail;

  // 如果当前没有发送任务，立即触发
  if (!tx_busy)
    UART_SendNextFromQueue();
}

//发送队列剩余可入队包数（环队满判据 (tail+1)%DEPTH==head，最多缓存 DEPTH-1 包）
uint8_t UART_TxFree(void)
{
  if (tx_tail >= tx_head)
    return (uint8_t)(TX_QUEUE_DEPTH - 1 - (tx_tail - tx_head));
  else
    return (uint8_t)((tx_head - tx_tail) - 1);
}

// 发送接口，不能在中断中使用
void UART_SendValue(const char str[], uint16_t value)
{
  static uint8_t temp_buf[TX_BUF_SIZE];     //261217改static，省256B栈
  int len = snprintf((char *)temp_buf, sizeof(temp_buf), "%s%d\r\n", str, value);

  if (len < 0)
    len = 0;
  if (len > TX_BUF_SIZE)
    len = TX_BUF_SIZE;

  UART_Enqueue(temp_buf, (uint16_t)len);
}

//不能在中断中使用
void UART_SendMessage(uint8_t *str, uint8_t len)
{
  static uint8_t temp_buf[TX_BUF_SIZE];   //261217改static
  uint16_t final_len = len;

  // 长度保护
  if (len > (TX_BUF_SIZE - 2)) // 留2字节给 \r\n
    len = TX_BUF_SIZE - 2;

  // 复制原始数据
  memcpy(temp_buf, str, len);
  final_len = len;

  // 处理结尾符\r\n
  if (final_len >= 2 && temp_buf[final_len - 2] == '\r' &&temp_buf[final_len - 1] == '\n')
  {
    ; // 已有 \r\n，什么都不做
  }
  else if (final_len >= 1 && temp_buf[final_len - 1] == '\r')
  {
    // 只有 \r，补 \n
    temp_buf[final_len++] = '\n';
  }
  else if (final_len >= 1 && temp_buf[final_len - 1] == '\n')
  {
    // 只有 \n，补 \r（把 \n 后移一位）
    temp_buf[final_len - 1] = '\r';
    temp_buf[final_len++] = '\n';
  }
  else
  {
    // 没有任何结尾符，补 \r\n
    temp_buf[final_len++] = '\r';
    temp_buf[final_len++] = '\n';
  }

  // 入队
  UART_Enqueue(temp_buf, final_len);
}

//不能在中断中使用
void UART_SendMessage_Param(const char *format, ...)
{
  static uint8_t temp_buf[TX_BUF_SIZE];     //261217改static
  va_list args;
  int16_t len;

  // 1. 初始化可变参数列表
  va_start(args, format);

  // 2. 格式化到临时缓冲区（vsnprintf 会自动加 '\0'）
  len = vsnprintf((char*)temp_buf, sizeof(temp_buf), format, args);

  // 3. 结束参数处理（必须调用，否则栈不平衡）
  va_end(args);

  // 4. 异常保护
  if (len < 0) return;

  // 5. 截断保护：vsnprintf 返回值是"本该写入的长度"，
  //    如果 >= TX_BUF_SIZE，说明被截断了，实际只写入了 TX_BUF_SIZE-1 字节
  if (len >= TX_BUF_SIZE)
    len = TX_BUF_SIZE - 1;

  // 6. 交给已有的发送接口（自动补 \r\n + 入队）
  UART_SendMessage(temp_buf, (uint16_t)len);
}

// 初始化
void UART_RXInit(void)
{
  // 清空接收缓冲区
  memset(UART_RXBuffer, 0, RX_BUF_SIZE);
  UART_RX_Idx = 0;
  UART_DataReady = 0;
  UART_RXOverFlow = 0;
  is_r = 0;

  // 启动第一个接收中断（单字节）
  HAL_UART_Receive_IT(&huart1, UART_RX, 1);
}

// 清空接收缓冲区
void UART_DeleteRXBuffer()
{
  memset(UART_RXBuffer, 0, RX_BUF_SIZE);
  UART_RX_Idx = 0;
}

// 接收完成回调（每收到一个字节触发）
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    // 上一包未处理，直接丢弃新字节
    if (UART_DataReady)
    {
      HAL_UART_Receive_IT(&huart1, UART_RX, 1);
      //UART_SendMessage("BUSY!\r\n", 7);
      return;
    }

    uint8_t data = UART_RX[0];

    // 普通字符：存进缓冲区
    if (data != '\r' && data != '\n')
    {
      if (UART_RX_Idx < (RX_BUF_SIZE - 1)) { // 留1字节给 '\0'
        UART_RXBuffer[UART_RX_Idx] = data;
        UART_RX_Idx++;
      }
      else
      {
        // 溢出：重置
        UART_RX_Idx = 0;
        UART_RXOverFlow = 1;
        UART_DeleteRXBuffer();
      }
      is_r = 0;
    }
    else if (data == '\r')
    {
      is_r = 1;
    }
    else if (data == '\n' && is_r == 1)
    {
      is_r = 0;
      // 加结束符
      UART_RXBuffer[UART_RX_Idx] = '\0';
      // 置标志
      UART_DataReady = 1;
      // 清零 idx，为下一包做准备
      UART_RX_Idx = 0;
    }

    // 重新开启下一次接收
    HAL_UART_Receive_IT(&huart1, UART_RX, 1);
  }
}

// 发送完成回调（自动取下一包）
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    tx_busy = 0;
    // 尝试发送队列中的下一包
    UART_SendNextFromQueue();
  }
}

// 错误回调（防止卡死）
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    HAL_UART_Abort(&huart1); // 终止当前传输
    tx_busy = 0;
    // 尝试重发队列中的当前包
    UART_SendNextFromQueue();
  }
}

//=================可能在中断中调用时，请使用这一版=========================

// 尝试从队列取一包发送
// 261217 队列状态 tx_head/tx_tail/tx_busy 主循环与中断版发送接口共用，
//        整段放短临界区（关中断），防止被 UART_Send*_ISR 打断后状态错乱
static void UART_SendNextFromQueue_ISR(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if (!tx_busy && tx_head != tx_tail)
  {
    UART_TxNode_TypeDef *p_node = &tx_queue[tx_head];
    if (HAL_UART_Transmit_IT(&huart1, p_node->data, p_node->len) == HAL_OK)
    {
      tx_busy = 1;
      tx_head = (tx_head + 1) % TX_QUEUE_DEPTH;
    }
    else
    {
      // 启动失败，强制复位（仅示例，可加重试）
      HAL_UART_Abort(&huart1);
      tx_busy = 0;
    }
  }
  // tx_busy 为 1（硬件忙）或 tx_head == tx_tail（队列空）时无事可做

  if (!primask)
    __enable_irq();   // 只在调用前中断是开着的时候才恢复打开（支持嵌套调用）
}

//中断版入队
static void UART_Enqueue_ISR(const uint8_t *data, uint16_t len)
{
  if (len == 0 || len > TX_BUF_SIZE)
    return;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  // 检查队列是否已满
  uint8_t next_tail = (tx_tail + 1) % (TX_QUEUE_DEPTH); //缓冲区共TX_QUEUE_DEPTH个包，0-TX_QUEUE_DEPTH循环
  if (next_tail != tx_head)   // 满（next_tail == tx_head）则丢弃新包，与原逻辑一致
  {
    // 复制数据
    memcpy(tx_queue[tx_tail].data, data, len);
    tx_queue[tx_tail].len = len;
    tx_tail = next_tail;

    // 如果当前没有发送任务，立即触发
    if (!tx_busy)
      UART_SendNextFromQueue_ISR();   // 内部同样用 primask 判断，嵌套调用安全
  }

  if (!primask)
    __enable_irq();
}

// 发送接口,可在中断调用
void UART_SendValue_ISR(const char str[], uint16_t value)
{
  uint8_t temp_buf[TX_BUF_SIZE];
  int len = snprintf((char *)temp_buf, sizeof(temp_buf), "%s%d\r\n", str, value);

  if (len < 0)
    len = 0;
  if (len > TX_BUF_SIZE)
    len = TX_BUF_SIZE;

  UART_Enqueue_ISR(temp_buf, (uint16_t)len);
}

void UART_SendMessage_ISR(uint8_t *str, uint8_t len)
{
  uint8_t temp_buf[TX_BUF_SIZE];
  uint16_t final_len = len;

  // 长度保护
  if (len > (TX_BUF_SIZE - 2)) // 留2字节给 \r\n
    len = TX_BUF_SIZE - 2;

  // 复制原始数据
  memcpy(temp_buf, str, len);
  final_len = len;

  // 处理结尾符\r\n
  if (final_len >= 2 && temp_buf[final_len - 2] == '\r' &&temp_buf[final_len - 1] == '\n')
  {
    ; // 已有 \r\n，什么都不做
  }
  else if (final_len >= 1 && temp_buf[final_len - 1] == '\r')
  {
    // 只有 \r，补 \n
    temp_buf[final_len++] = '\n';
  }
  else if (final_len >= 1 && temp_buf[final_len - 1] == '\n')
  {
    // 只有 \n，补 \r（把 \n 后移一位）
    temp_buf[final_len - 1] = '\r';
    temp_buf[final_len++] = '\n';
  }
  else
  {
    // 没有任何结尾符，补 \r\n
    temp_buf[final_len++] = '\r';
    temp_buf[final_len++] = '\n';
  }

  // 入队
  UART_Enqueue_ISR(temp_buf, final_len);
}

void UART_SendMessage_Param_ISR(const char *format, ...)
{
  uint8_t temp_buf[TX_BUF_SIZE];
  va_list args;
  int16_t len;

  // 1. 初始化可变参数列表
  va_start(args, format);

  // 2. 格式化到临时缓冲区（vsnprintf 会自动加 '\0'）
  len = vsnprintf((char*)temp_buf, sizeof(temp_buf), format, args);

  // 3. 结束参数处理（必须调用，否则栈不平衡）
  va_end(args);

  // 4. 异常保护
  if (len < 0) return;

  // 5. 截断保护：vsnprintf 返回值是"本该写入的长度"，
  //    如果 >= TX_BUF_SIZE，说明被截断了，实际只写入了 TX_BUF_SIZE-1 字节
  if (len >= TX_BUF_SIZE)
    len = TX_BUF_SIZE - 1;

  // 6. 交给中断版
  UART_SendMessage_ISR(temp_buf, (uint16_t)len);
}
