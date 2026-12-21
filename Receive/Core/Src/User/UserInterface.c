#include "UserInterface.h"
#include "Receiver.h"
#include "stm32f103xb.h"
#include "stm32f1xx_hal_tim.h"
#include <stdint.h>
#include <string.h>

uint16_t mstick = 0;  //1ms时钟
uint8_t ReceiverBuffer[NEC_BUFFER_LENGTH] = {0};    //已完成的帧（就绪缓冲，UART只读）
static uint8_t recv_staging[NEC_BUFFER_LENGTH];     //当前红外线正在接收的数据（接收器只写，遇到/r/n行尾才提交）
static uint8_t tx_copy[NEC_BUFFER_LENGTH];          //发送副本（UART发送期间持有，与接收缓冲解耦）
uint8_t BufferPointer = 0;    //正在写的缓冲区位（指向 recv_staging）
uint8_t received = 0;       //接收到"/r/n"，认为主机传输完成
static uint8_t recv_is_r = 0;       //辅助处理 \r\n：上一字节是否为 '\r'
static uint8_t recv_overflow = 0;   //本行溢出标志：丢弃直到行尾
static const char *tx_ptr = NULL;   
static uint16_t tx_remain = 0;

void SysInit()
{
  UART_RXInit();    //初始化UART接收
  OLED_Clear();
  OLED_Init();      //初始化OLED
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
  if(captured == 1)
  {
    captured = 0;

    uint32_t raw = nec_data;    //先读出，避免校验期间被中断改写

    // Receiver.c 中接收时右移、新位从最高位填入，因此第1个收到的位落在 bit0
    // NEC 帧顺序：地址(LSB先) -> 地址反码 -> 数据(LSB先) -> 数据反码
    uint8_t addr1 = (uint8_t)(raw & 0xFFU);          //第1个字节是地址
    uint8_t addr2 = (uint8_t)((raw >> 8) & 0xFFU);   //第2个字节是地址的反码
    uint8_t data1 = (uint8_t)((raw >> 16) & 0xFFU);  //第3个字节是数据
    uint8_t data2 = (uint8_t)((raw >> 24) & 0xFFU);  //第4个字节是数据的反码
    if(addr1 != NEC_ADDRESS || addr2 != (uint8_t)(~addr1) || data1 != (uint8_t)(~data2))
    {
      nec_data = 0;   //校验失败，丢弃
      return;
    }

    // 缓冲装填：一帧数据流的结尾为 "\r\n"（不写入缓冲区，与 UART 接收处理一致）
    if(data1 != '\r' && data1 != '\n')  //有效数据
    {
      if(recv_overflow == 0)    //没有溢出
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
    }
    else if(data1 == '\n' && recv_is_r == 1)    //收到连续的"/r/n"，有效数据
    {
      recv_is_r = 0;

      if(recv_overflow == 0)
      {
        recv_staging[BufferPointer] = '\0';   //字符串结束符
        // 只有上一帧已被消费时才提交，否则丢弃本帧，绝不覆盖未读的 ReceiverBuffer
        if(received == 0)
        {
          memcpy(ReceiverBuffer, recv_staging, BufferPointer + 1);
          received = 1;                       //通知主循环：一帧接收完成
        }
        BufferPointer = 0;                    //为下一帧做准备
      }
      else
      {
        // 超长行：整行丢弃并清空暂存区
        memset(recv_staging, 0, NEC_BUFFER_LENGTH);
        BufferPointer = 0;
        recv_overflow = 0;
      }
    }
  }
}

void OLED_Process()
{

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
    memcpy(tx_copy, ReceiverBuffer, len + 1);   // 拷入发送专用缓冲
    received = 0;                               // 接收缓冲可以安全复用
    UART_SendLong_Start(tx_copy, len);          // tx_ptr 指向 tx_copy，不再指向 ReceiverBuffer
  }
  UART_SendLong_Poll();
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM4)
  {
    mstick = (mstick + 1) % 1000;
  }
}