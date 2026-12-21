#include "UserInterface.h"
#include "Receiver.h"
#include "stm32f103xb.h"
#include "stm32f1xx_hal_tim.h"
#include <stdint.h>

uint16_t mstick = 0;  //1ms时钟
uint8_t ReceiverBuffer[NEC_BUFFER_LENGTH] = {0};    //红外收发缓冲区
uint8_t BufferPointer = 0;    //正在写的缓冲区位
uint8_t received = 0;       //接收到"/r/n"，认为主机传输完成
static uint8_t recv_is_r = 0;       //辅助处理 \r\n：上一字节是否为 '\r'
static uint8_t recv_overflow = 0;   //本行溢出标志：丢弃直到行尾

void SysInit()
{
  UART_RXInit();    //初始化UART接收
  OLED_Clear();
  OLED_Init();      //初始化OLED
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
          ReceiverBuffer[BufferPointer++] = data1;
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
        ReceiverBuffer[BufferPointer] = '\0';   //字符串结束符
        received = 1;                           //通知主循环：一帧接收完成
        BufferPointer = 0;                      //为下一帧做准备
      }
      else
      {
        // 超长行：整行丢弃并清空缓冲区
        memset(ReceiverBuffer, 0, NEC_BUFFER_LENGTH);
        BufferPointer = 0;
        recv_overflow = 0;
      }
    }
  }
}

void OLED_Process()
{
  //OLED_ShowString(0, 0, , 1);
}

void UART_Process()
{

}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM4)
  {
    mstick = (mstick + 1) % 1000;
  }
}