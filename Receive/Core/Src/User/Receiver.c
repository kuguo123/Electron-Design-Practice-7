#include "Receiver.h"
#include <stdint.h>

// 全局变量
volatile uint32_t nec_data = 0;   //本次数据，一个数据32B
volatile uint8_t  nec_bit_cnt = 0;
//volatile uint8_t  nec_state = 0; // 0=准备接收引导码, 1=准备接收数据
volatile uint8_t  nec_state = 0;  // 0=等待9ms引导低电平, 1=等待4.5ms引导高电平, 2=接收32位数据
volatile uint32_t high_time, low_time, period;
volatile uint8_t  captured = 0;   //已收到数据

// void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
// {
//   if(htim->Instance == TIM3 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
//   {
//     // 读取周期和高电平时间
//     period    = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);   //高电平的时间
//     high_time = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);   //低电平的实际
//     low_time  = period - high_time; // 低电平时间

//     if(nec_state == 0)
//     {
//       // 识别引导码：9ms低 + 4.5ms高
//       if(low_time > 8000 && low_time < 10000 &&
//           high_time > 4000 && high_time < 5000)
//       {
//         nec_state = 1;
//         nec_bit_cnt = 0;
//         nec_data = 0;
//       }
//     }
//     else // nec_state == 1，接收32位数据
//     {
//       // 位周期应为 2.25ms（0.56ms低 + 0.56/1.69ms高）
//       if(low_time > 400 && low_time < 700)
//       {
//         if(high_time > 400 && high_time < 700)
//         {
//           // 逻辑 0
//           nec_data >>= 1; // LSB在前，右移腾出最高位
//         }
//         else if(high_time > 1500 && high_time < 1900)
//         {
//           // 逻辑 1
//           nec_data = (nec_data >> 1) | 0x80000000;
//         }
//         nec_bit_cnt++;
//       }

//       // 收满32位，跳出
//       if(nec_bit_cnt >= 32)
//       {
//         nec_state = 0;
//         // 此时 nec_data 即完整帧，可送入解析函数
//         received = 1;
//       }
//     }
//   }
// }

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM3 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
  {
    // TIM3 PWM输入模式：TI1FP1 上升沿复位并捕获到 CCR1，TI1FP2(IC2) 下降沿捕获到 CCR2
    // 每次上升沿回调中：
    //   period    = CCR1 = 相邻两个上升沿的时间间隔（高+低）
    //   high_time = CCR2 = 紧邻本次上升沿之前的高电平时间
    //   low_time  = period - high_time = 紧邻本次上升沿之前的低电平时间
    // 即同一次回调拿到的是“先高后低”两个脉宽
    period    = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);   //周期
    high_time = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);   //高电平时间
    low_time  = (uint16_t)(period - high_time);  //16位模减，空闲间隔>65.5ms时也正确

    switch(nec_state)
    {
      case 0:
        // 等待引导码的9ms低电平：它前面的高电平是空闲电平，长度任意，不能参与判据
        if(low_time > 8000 && low_time < 10000)
        {
          nec_state = 1;
        }
        break;

      case 1:
        // 4.5ms引导高电平出现在下一次回调里，并与第0位数据的0.56ms低脉冲配对
        if(high_time > 4000 && high_time < 5000 &&
           low_time > 400 && low_time < 700)
        {
          nec_state = 2;
          nec_bit_cnt = 0;
          nec_data = 0;
        }
        else
        {
          nec_state = 0;   //不是标准引导码（如重复码/干扰），重新等待
        }
        break;

      case 2:
        // 接收32位数据：high_time 是上一位数据的间隔（0.56ms=逻辑0，1.69ms=逻辑1）
        if(low_time > 400 && low_time < 700)   //当前位/停止位的0.56ms低脉冲
        {
          if(high_time > 400 && high_time < 700)
          {
            // 逻辑 0
            nec_data >>= 1; // LSB在前，右移腾出最高位
            nec_bit_cnt++;
          }
          else if(high_time > 1500 && high_time < 1900)
          {
            // 逻辑 1
            nec_data = (nec_data >> 1) | 0x80000000;
            nec_bit_cnt++;
          }
          else
          {
            // 高电平宽度既不是0也不是1，错误帧，丢弃
            nec_state = 0;
            break;
          }

          // 第32位（bit31）的间隔在尾部停止位的0.56ms低脉冲结束时才被读到
          if(nec_bit_cnt >= 32)
          {
            nec_state = 0;
            // 此时 nec_data 即完整帧，可送入解析函数
            captured = 1;
          }
        }
        else
        {
          // 低电平脉宽异常，错误帧，丢弃
          nec_state = 0;
        }
        break;

      default:
        nec_state = 0;
        break;
    }
  }
}