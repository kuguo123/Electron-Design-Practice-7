#include "UserInterface.h"
#include "Button.h"
#include "Receiver.h"
#include "ModbusPort.h"
#include "main.h"
#include "oled.h"
#include "stm32f103xb.h"
#include "stm32f1xx_hal_gpio.h"
#include "stm32f1xx_hal_tim.h"
#include "tim.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

uint16_t mstick = 0;  //1ms时钟
uint8_t ReceiverBuffer[NEC_BUFFER_LENGTH] = "20050108nsx\r\n";    //已完成的帧（就绪缓冲，UART只读）
static uint8_t recv_staging[NEC_BUFFER_LENGTH];     //当前红外线正在接收的数据（接收器只写，遇到/r/n行尾才提交）
static uint8_t tx_copy[NEC_BUFFER_LENGTH];          //发送副本（UART发送期间持有，与接收缓冲解耦）
uint8_t BufferPointer = 0;    //正在写的缓冲区位（指向 recv_staging）
uint8_t received = 0;       //接收到"/r/n"，认为主机传输完成
static uint8_t recv_is_r = 0;       //辅助处理 \r\n：上一字节是否为 '\r'
static uint8_t recv_overflow = 0;   //本行溢出标志：丢弃直到行尾
/* 调试计数：定位“第1条正常、之后收不到”停在哪一级 */
volatile uint32_t recv_commit_count = 0;    // 收到 \r\n 且成功提交 ReceiverBuffer 的次数
volatile uint32_t recv_busy_drop_count = 0; // 收到 \r\n 时 received!=0 被丢弃的次数
volatile uint32_t oled_consume_count = 0;   // OLED_Process 取走 received 的次数
volatile uint32_t recv_invalid_frame_count = 0; // 地址/反码校验失败被丢弃的 NEC 帧数
volatile uint32_t recv_lf_unpaired_count = 0;   // 收到 '\n' 但前一帧不是 '\r' 的次数
volatile uint32_t recv_cr_count = 0;            // 成功解码出 '\r' 的次数
volatile uint32_t recv_empty_line_ignore_count = 0; // 忽略的空白行（连续/多余 \r\n）次数
volatile uint32_t recv_nul_drop_count = 0;          // 忽略的 NUL(0x00) 数据帧次数（文本协议中非法）
static const char *tx_ptr = NULL;   
static uint16_t tx_remain = 0;
Key_TypeDef up_key, down_key;
/* 3 条历史消息：Buffer1=最新，Buffer2=上一条，Buffer3=最早 */
uint8_t OLEDMsgBuffer1[NEC_BUFFER_LENGTH], OLEDMsgBuffer2[NEC_BUFFER_LENGTH], OLEDMsgBuffer3[NEC_BUFFER_LENGTH];
#define OLED_MSG_HISTORY_MAX   3U
static uint8_t *const OLEDMsgBufferTab[OLED_MSG_HISTORY_MAX] = {
  OLEDMsgBuffer1, OLEDMsgBuffer2, OLEDMsgBuffer3
};
static uint8_t history_count = 0U;   // 已保存的历史消息数量（0~3）
static uint8_t history_pos = 0U;     // 当前查看位置：0=最新，1=上一条，2=最早
static uint8_t oled_msg_dirty = 0U;  // 当前查看的消息需要重绘

static void OLED_MessageUpdate(void);

//OLED字符串缓存
char OLEDBuffer1[OLED_COLS + 1];
char OLEDBuffer2[OLED_COLS + 1];
char OLEDBuffer3[OLED_COLS + 1];
char OLEDBuffer4[OLED_COLS + 1];
char OLEDBuffer5[OLED_COLS + 1];
char OLEDBuffer6[OLED_COLS + 1];
char OLEDBuffer7[OLED_COLS + 1];
char OLEDBuffer8[OLED_COLS + 1];
static char *const OLEDBufferTab[OLED_ROWS] = {
  OLEDBuffer1, OLEDBuffer2, OLEDBuffer3, OLEDBuffer4,
  OLEDBuffer5, OLEDBuffer6, OLEDBuffer7, OLEDBuffer8
};

void SysInit()
{
  ModbusPort_Init();  //初始化 MODBUS RTU 从机并启动 USART1 单字节中断接收（取代原文本接收 UART_RXInit）
  OLED_Clear();
  OLED_Init();      //初始化OLED
  HAL_TIM_Base_Start(&htim3);   //启动TIM3
  HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);
  HAL_TIM_IC_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_Base_Start_IT(&htim4);
  Key_Init(&up_key, 20);
  Key_Init(&down_key, 20);
}

// 启动一次长数据发送
static void UART_SendLong_Start(const uint8_t *data, uint16_t len)
{
  tx_ptr = (const char *)data;    //拷贝指针
  tx_remain = len;    //字符串长度
}

// 在 UART_Process() 主循环里反复调用，发送数据
static void UART_SendLong_Poll(void)
{
  while (tx_remain > 0 && UART_TxFree() > 0)    //有数据，且有空位
  {
    uint16_t n = tx_remain;
    if (n > TX_BUF_SIZE - 2)   // UART_SendMessage 参数是 uint8_t，单包 ≤ 254
      n = TX_BUF_SIZE - 2;

    UART_SendMessage((uint8_t *)tx_ptr, (uint8_t)n);  // 占 1 个队列位
    tx_ptr    += n;
    tx_remain -= n;
  }
  // tx_remain 仍 > 0 说明队列满了，下一次循环继续；数据在 tx_ptr 指向的源缓冲里，不会丢
}

void Receiver_Process()
{
  Receiver_IdleCheck();   //半帧超过20ms无新边沿则复位NEC状态机，避免残留状态吞掉下一帧

  uint32_t raw;
  if(Receiver_GetFrame(&raw))   //从完成帧队列取一帧（与 ISR 移位寄存器分离，不会读到半帧）
  {

    // Receiver.c 中接收时右移、新位从最高位填入，因此第1个收到的位落在 bit0
    // NEC 帧顺序：地址(LSB先) -> 地址反码 -> 数据(LSB先) -> 数据反码
    uint8_t addr1 = (uint8_t)(raw & 0xFFU);          //第1个字节是地址
    uint8_t addr2 = (uint8_t)((raw >> 8) & 0xFFU);   //第2个字节是地址的反码
    uint8_t data1 = (uint8_t)((raw >> 16) & 0xFFU);  //第3个字节是数据
    uint8_t data2 = (uint8_t)((raw >> 24) & 0xFFU);  //第4个字节是数据的反码
    if(addr1 != NEC_ADDRESS || addr2 != (uint8_t)(~addr1) || data1 != (uint8_t)(~data2))
    {
      //只丢弃主循环取出的这一帧，绝不回写 ISR 的移位寄存器
      recv_invalid_frame_count++;
      return;
    }

    // 缓冲装填：一帧数据流的结尾为 "\r\n"（不写入缓冲区，与 UART 接收处理一致）
    if(data1 != '\r' && data1 != '\n')  //有效数据
    {
      if(data1 == 0x00U)    //'\0'不是文本协议里的有效字符，丢弃，避免提前截断字符串
      {
        recv_nul_drop_count++;
      }
      else if(recv_overflow == 0)    //没有溢出
      {
        if(BufferPointer < NEC_BUFFER_LENGTH - 1)   //留1字节给 '\0'
        {
          recv_staging[BufferPointer++] = data1;    //写入数据
        }
        else
        {
          recv_overflow = 1;   //缓冲区溢出
        }
      }
      recv_is_r = 0;
    }
    else if(data1 == '\r')    //这一次是'/r'
    {
      recv_is_r = 1;
      recv_cr_count++;
    }
    else if(data1 == '\n' && recv_is_r == 1)    //收到连续的"/r/n"，有效数据
    {
      recv_is_r = 0;

      if(recv_overflow != 0)    //溢出了：整行丢弃并清空暂存区
      {
        memset(recv_staging, 0, NEC_BUFFER_LENGTH);
        BufferPointer = 0;
        recv_overflow = 0;
      }
      else if(BufferPointer == 0U)    //空行（多余的一对 \r\n）：不提交、不写 staging[0]
      {
        recv_empty_line_ignore_count++;
      }
      else    //没有溢出且行内有数据
      {
        uint8_t line_len = BufferPointer;      //本行有效字符数
        recv_staging[line_len] = '\0';         //字符串结束符

        // // 清理上一行更长时残留的尾部字节，避免调试时误把旧数据当成当前字符串
        // if((uint16_t)line_len + 1U < NEC_BUFFER_LENGTH)
        // {
        //   memset(&recv_staging[line_len + 1U], 0, NEC_BUFFER_LENGTH - line_len - 1U);
        // }

        // 只有上一帧已被消费时才提交，否则丢弃本帧，绝不覆盖未读的 ReceiverBuffer
        if(received == 0)
        {
          memcpy(ReceiverBuffer, recv_staging, (size_t)line_len + 1U);
          if((uint16_t)line_len + 1U < NEC_BUFFER_LENGTH)
          {
            memset(&ReceiverBuffer[line_len + 1U], 0, NEC_BUFFER_LENGTH - line_len - 1U);
          }
          ModbusPort_SetIRString(ReceiverBuffer, line_len);   // 同步给 MODBUS 保持寄存器，主站可用 FC03 读取
          received = 1;                       //通知主循环：一帧接收完成
          recv_commit_count++;
        }
        else
        {
          recv_busy_drop_count++;             // 调试：上一行未被 OLED_Process 取走
        }
        BufferPointer = 0;                    //为下一帧做准备
      }
    }
    else if(data1 == '\n')    //收到了 '\n'，但前一帧不是 '\r'（或 '\r' 帧校验失败/丢失）
    {
      recv_lf_unpaired_count++;
      recv_is_r = 0;
    }
  }
}

void GPIO_Process()
{
  if(up_key.LowPressFlag)
  {
    up_key.LowPressFlag = 0;
    // 上翻：查看更早的一条消息（位置号增大，最多到 history_count-1）
    if((uint8_t)(history_pos + 1U) < history_count)
    {
      history_pos++;
      oled_msg_dirty = 1U;
    }
  }

  if(down_key.LowPressFlag)
  {
    down_key.LowPressFlag = 0;
    // 下翻：回到更新的一条消息（位置号减小，最小为 0=最新）
    if(history_pos > 0U)
    {
      history_pos--;
      oled_msg_dirty = 1U;
    }
  }

  OLED_MessageUpdate();   // DMA 空闲时立即重绘；若正在刷新则等 OLED_Process() 再重试
}

//屏幕最多显示21*8个 ASCII字符
/*
 * 字符串分段：把长度为 n 的字符串按每行 OLED_COLS(21) 个字符拆分到 OLEDBuffer1..8
 *  - 最多容纳 21*8=168 个字符，超出部分截断
 *  - 每行不足 21 字符的位置用空格补齐（显示时可直接整行覆盖旧内容）
 *  - 每个缓冲区第 22 字节固定为 '\0'
 */
void OLED_SplitString(const char *str, uint16_t n)
{
  if(str == NULL)
    n = 0;

  for(uint8_t row = 0; row < OLED_ROWS; row++)
  {
    char *line = OLEDBufferTab[row];      //行起始地址，也就是输出小字符串的地址
    uint16_t base = (uint16_t)row * OLED_COLS;  //在大字符串中，该行首列的偏移量
    uint8_t col;  //列

    for(col = 0; col < OLED_COLS; col++)
    {
      if(base + col < n && str[base + col] != '\0')   //在这一行、这一列的字符串不是\0
        line[col] = str[base + col];
      else
        line[col] = '\0';     //补齐结束符
    }
    line[OLED_COLS] = '\0';   //最后一个一定是\0
  }
}

/**
 * @brief 将当前 history_pos 指向的消息显示到 OLED 并启动 DMA 刷新
 * @note  仅当有重绘请求且 OLED DMA 空闲时执行；DMA 忙时保留 dirty 标志，
 *        由下一轮主循环的 OLED_Process() 重试，避免在 DMA 传输中改 GRAM 导致撕裂。
 */
static void OLED_MessageUpdate(void)
{
  if(oled_msg_dirty == 0U || OLED_IsBusy())
    return;

  oled_msg_dirty = 0U;
  const uint8_t *msg = OLEDMsgBufferTab[history_pos];
  uint16_t len = strlen((const char *)msg);
  if(len > NEC_BUFFER_LENGTH - 1U)
    len = NEC_BUFFER_LENGTH - 1U;

  OLED_Clear();
  OLED_SplitString((const char *)msg, len);
  OLED_ShowString(1, 0, OLEDBuffer1, 1);
  OLED_ShowString(1, 8, OLEDBuffer2, 1);
  OLED_ShowString(1, 16, OLEDBuffer3, 1);
  OLED_ShowString(1, 24, OLEDBuffer4, 1);
  OLED_ShowString(1, 32, OLEDBuffer5, 1);
  OLED_ShowString(1, 40, OLEDBuffer6, 1);
  OLED_ShowString(1, 48, OLEDBuffer7, 1);
  OLED_ShowString(1, 56, OLEDBuffer8, 1);
  OLED_Refresh_DMA();
}

void OLED_Process()
{
  if(received != 0)   //收到完整一帧就立即入库并显示
  {
    // 历史消息后移：Buffer1(最新) -> Buffer2，Buffer2 -> Buffer3，丢弃最早的 Buffer3
    memcpy(OLEDMsgBuffer3, OLEDMsgBuffer2, NEC_BUFFER_LENGTH);
    memcpy(OLEDMsgBuffer2, OLEDMsgBuffer1, NEC_BUFFER_LENGTH);

    uint16_t len = strlen((char*)ReceiverBuffer);
    if(len > NEC_BUFFER_LENGTH - 1U)
      len = NEC_BUFFER_LENGTH - 1U;
    memcpy(OLEDMsgBuffer1, ReceiverBuffer, len + 1U);   // 新消息放到 Buffer1
    received = 0;   // 已拷入历史缓冲，释放 ReceiverBuffer 供下一帧使用
    oled_consume_count++;

    if(history_count < OLED_MSG_HISTORY_MAX)
      history_count++;
    history_pos = 0U;      // 新消息到达后自动回到最新一条
    oled_msg_dirty = 1U;
  }

  OLED_ProcessDMA();       // 推进正在进行的 DMA 刷新
  OLED_MessageUpdate();    // DMA 空闲后绘制当前查看的消息
}

//发送收到的数据，UTF-8编码
void UART_Process()
{
  // 发送副本空闲时才接收新帧；先拷贝，再释放 ReceiverBuffer
  if(received != 0 && tx_remain == 0)
  {
    uint16_t len = strlen((char*)ReceiverBuffer);
    if(len > NEC_BUFFER_LENGTH - 1)
      len = NEC_BUFFER_LENGTH - 1;
    memcpy(tx_copy, ReceiverBuffer, len + 1);     // 拷入发送专用缓冲
    received = 0;                                 // 接收缓冲可以安全复用
    UART_SendLong_Start(tx_copy, len);      //发送缓存副本
  }
  UART_SendLong_Poll();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM4)
  {
    mstick = (mstick + 1) % 1000;
    Key_Scan(&up_key, HAL_GPIO_ReadPin(OLED_UP_GPIO_Port, OLED_UP_Pin));
    Key_Scan(&down_key, HAL_GPIO_ReadPin(OLED_DOWN_GPIO_Port, OLED_DOWN_Pin));
  }
}