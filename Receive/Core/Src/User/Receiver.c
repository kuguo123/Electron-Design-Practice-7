#include "Receiver.h"
#include <stdint.h>

/* ========================== NEC 脉宽判据（单位：µs） ==========================
 * 接收器使用 HS0038，输出低电平=38kHz 载波突发，高电平=无载波间隔。
 * 标称值：引导低 9000、引导高 4500、每位低 562、逻辑0高 562、逻辑1高 1687。
 * 下表中的范围适当放宽，用于容忍 HS0038 脉宽失真、发射端时钟偏差和边沿抖动：
 *   - 引导低：7800~10200（标称 9000）
 *   - 引导高：3800~5200（标称 4500）
 *   - 载波突发低：350~800（标称 562）
 *   - 逻辑0高：350~800（标称 562）
 *   - 逻辑1高：1250~2150（标称 1687）
 */
#define NEC_LEADER_LOW_MIN_US    7800U
#define NEC_LEADER_LOW_MAX_US    10200U
#define NEC_LEADER_HIGH_MIN_US   3800U
#define NEC_LEADER_HIGH_MAX_US   5200U
#define NEC_BURST_MIN_US         350U
#define NEC_BURST_MAX_US         800U
#define NEC_ZERO_MIN_US          350U
#define NEC_ZERO_MAX_US          800U
#define NEC_ONE_MIN_US           1250U
#define NEC_ONE_MAX_US           2150U
#define NEC_IDLE_TIMEOUT_MS      20U      /* 超过 20ms 没有新捕获边沿，认为半帧已作废 */

#define NEC_IS_IN(v, lo, hi)     (((v) >= (lo)) && ((v) <= (hi)))
#define NEC_IS_LEADER_LOW(v)     NEC_IS_IN((v), NEC_LEADER_LOW_MIN_US, NEC_LEADER_LOW_MAX_US)
#define NEC_IS_LEADER_HIGH(v)    NEC_IS_IN((v), NEC_LEADER_HIGH_MIN_US, NEC_LEADER_HIGH_MAX_US)
#define NEC_IS_BURST(v)          NEC_IS_IN((v), NEC_BURST_MIN_US, NEC_BURST_MAX_US)
#define NEC_IS_ZERO(v)           NEC_IS_IN((v), NEC_ZERO_MIN_US, NEC_ZERO_MAX_US)
#define NEC_IS_ONE(v)            NEC_IS_IN((v), NEC_ONE_MIN_US, NEC_ONE_MAX_US)

// 全局变量
volatile uint32_t nec_data = 0;   //本次数据，一个数据32B
volatile uint8_t  nec_bit_cnt = 0;
//volatile uint8_t  nec_state = 0; // 0=准备接收引导码, 1=准备接收数据
volatile uint8_t  nec_state = 0;  // 0=等待9ms引导低电平, 1=等待4.5ms引导高电平, 2=接收32位数据
volatile uint32_t high_time, low_time, period;
volatile uint8_t  captured = 0;   //已收到数据
/* 调试用：最近一次捕获到的脉宽和错误计数，可在 Watch 中观察干扰出现在哪一段 */
volatile uint16_t nec_dbg_high = 0, nec_dbg_low = 0;
volatile uint32_t nec_err_count = 0;
volatile uint32_t nec_capture_count = 0;   // TIM3 每次上升沿捕获回调计数
volatile uint32_t nec_frame_count = 0;     // 成功收满 32 位并置 captured 的帧计数
static volatile uint32_t nec_last_capture_ms = 0;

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

    nec_capture_count++;
    nec_last_capture_ms = HAL_GetTick();
    nec_dbg_high = (uint16_t)high_time;
    nec_dbg_low  = (uint16_t)low_time;

    switch(nec_state)
    {
      case 0:
        // 等待引导码的9ms低电平：它前面的高电平是空闲电平，长度任意，不能参与判据
        if(NEC_IS_LEADER_LOW(low_time))
        {
          nec_state = 1;
          nec_bit_cnt = 0;
          nec_data = 0;
        }
        break;

      case 1:
        // 4.5ms引导高电平出现在下一次回调里，并与第0位数据的0.56ms低脉冲配对
        if(NEC_IS_LEADER_HIGH(high_time) && NEC_IS_BURST(low_time))
        {
          nec_state = 2;
          nec_bit_cnt = 0;
          nec_data = 0;
        }
        else if(NEC_IS_LEADER_LOW(low_time))
        {
          // 上一个 9ms 低只是干扰（后面不是 4.5ms 高），而本次回调的低电平
          // 又正好是下一帧的 9ms 引导低：直接保留在状态1等待它的 4.5ms 高，
          // 避免错过紧随其后的有效帧。
          nec_state = 1;
          nec_err_count++;
        }
        else
        {
          nec_state = 0;   //不是标准引导码（如重复码/干扰），重新等待
          nec_err_count++;
        }
        break;

      case 2:
        // 接收32位数据：high_time 是上一位数据的间隔（0.56ms=逻辑0，1.69ms=逻辑1）
        if(NEC_IS_BURST(low_time))   //当前位/停止位的0.56ms低脉冲
        {
          if(NEC_IS_ZERO(high_time))
          {
            // 逻辑 0
            nec_data >>= 1; // LSB在前，右移腾出最高位
            nec_bit_cnt++;
          }
          else if(NEC_IS_ONE(high_time))
          {
            // 逻辑 1
            nec_data = (nec_data >> 1) | 0x80000000;
            nec_bit_cnt++;
          }
          else
          {
            // 高电平宽度既不是0也不是1，错误帧，丢弃并回到状态0等待下一帧引导码
            nec_state = 0;
            nec_bit_cnt = 0;
            nec_err_count++;
            break;
          }

          // 第32位（bit31）的间隔在尾部停止位的0.56ms低脉冲结束时才被读到
          if(nec_bit_cnt >= 32)
          {
            nec_state = 0;
            nec_bit_cnt = 0;
            nec_frame_count++;
            // 此时 nec_data 即完整帧，可送入解析函数
            captured = 1;
          }
        }
        else if(NEC_IS_LEADER_LOW(low_time))
        {
          // 当前低电平不是数据位的 0.56ms 突发，而是下一帧的 9ms 引导低：
          // 说明本帧已经中途损坏。直接切到状态1，把当前低电平当作新帧引导，
          // 不能先回状态0再丢弃它，否则会把随后的有效帧也一起丢掉。
          nec_state = 1;
          nec_bit_cnt = 0;
          nec_data = 0;
          nec_err_count++;
        }
        else
        {
          // 低电平脉宽异常，错误帧，丢弃
          nec_state = 0;
          nec_bit_cnt = 0;
          nec_err_count++;
        }
        break;

      default:
        nec_state = 0;
        break;
    }
  }
}

/**
 * @brief 半帧超时复位：主循环调用（Receiver_Process 开头）
 * @note  正常一帧最大间隔是引导后的 4.5ms 高或逻辑1的 1.7ms 高；
 *        超过 20ms 没有新的捕获边沿，说明本帧被干扰截断，复位状态机等待下一帧。
 *        回调里还做了“当前低电平即 9ms 引导”的重同步，双保险防止丢下一帧。
 */
void Receiver_IdleCheck(void)
{
  if(nec_state != 0U && (HAL_GetTick() - nec_last_capture_ms) > NEC_IDLE_TIMEOUT_MS)
  {
    nec_state = 0U;
    nec_bit_cnt = 0U;
  }
}