#include "Receiver.h"
#include <stdint.h>

// 全局变量
volatile uint32_t nec_data = 0;   //本次数据，一个数据32B
volatile uint8_t  nec_bit_cnt = 0;
volatile uint8_t  nec_state = 0;  // 0=准备接收引导码, 1=准备接收数据
volatile uint32_t high_time, low_time, period;
volatile uint8_t  captured = 0;   //已收到数据

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM3 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
  {
    // 读取周期和高电平时间
    period    = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);   //高电平的时间
    high_time = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);   //低电平的实际
    low_time  = period - high_time; // 低电平时间

    if(nec_state == 0)
    {
      // 识别引导码：9ms低 + 4.5ms高
      if(low_time > 8000 && low_time < 10000 &&
          high_time > 4000 && high_time < 5000)
      {
        nec_state = 1;
        nec_bit_cnt = 0;
        nec_data = 0;
      }
    }
    else // nec_state == 1，接收32位数据
    {
      // 位周期应为 2.25ms（0.56ms低 + 0.56/1.69ms高）
      if(low_time > 400 && low_time < 700)
      {
        if(high_time > 400 && high_time < 700)
        {
          // 逻辑 0
          nec_data >>= 1; // LSB在前，右移腾出最高位
        }
        else if(high_time > 1500 && high_time < 1900)
        {
          // 逻辑 1
          nec_data = (nec_data >> 1) | 0x80000000;
        }
        nec_bit_cnt++;
      }

      // 收满32位，跳出
      if(nec_bit_cnt >= 32)
      {
        nec_state = 0;
        // 此时 nec_data 即完整帧，可送入解析函数
        captured = 1;
      }
    }
  }
}