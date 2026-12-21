/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Button_det.c
  * @brief          : 非阻塞式按键检测（需在1ms定时中断中调用）
  * @note           : 支持消抖、边沿检测、长按时间测量
  * @note           : 使用后需手动清零标志位（HighPressFlag / LowPressFlag 等）
  ******************************************************************************
  */
/* USER CODE END Header */

#include "Button.h"

/**
  * @brief 初始化按键检测对象
  * @param Key         按键结构体指针
  * @param JitterTime  消抖时间（单位：ms，建议 10~50）
  */
void Key_Init(Key_TypeDef* Key, uint16_t JitterTime)
{
  if (Key == NULL) return;

  //Key->JitterTime = JitterTime;     //哪个**填了0？？？
  Key->JitterTime = (JitterTime < 1) ? 1 : JitterTime;
  Key->HighLevelTime = 0;
  Key->LowLevelTime = 0;
  Key->HighPressFlag = 0;
  Key->LowPressFlag = 0;
  Key->LastHighTime = 0;
  Key->LastLowTime = 0;
  Key->RisingEdgeFlag = 0;
  Key->FallingEdgeFlag = 0;
  Key->Inited = 0;            // 重新初始化后，下一次 Key_Scan 需先同步初始电平
}

/**
  * @brief 按键扫描函数（必须在 1ms 定时中断中调用）
  * @param Key        按键结构体指针
  * @param PinLevel   当前引脚电平（0=低电平，1=高电平，非零值视为高电平）
  * @note  调用频率必须严格为 1ms，否则消抖时间会偏差
  */
void Key_Scan(Key_TypeDef* Key, uint8_t PinLevel)
{
  if (Key == NULL) return;

  /* 首次扫描：只同步初始电平，不产生任何事件（261214）
    * 计数器初值为0，模块分不清"电平刚变成这样"和"电平一直就是这样"；
    * 若直接计数，上电时静止电平会在 JitterTime 毫秒后触发一次该电平的 PressFlag（假按键）
    * 这里把当前电平的计数值直接置为饱和值 65534：
    * 它不等于 JitterTime，所以不触发 PressFlag，也不会置边沿标志。
    * 上电时被按住的键同样不触发，须松开后重新按下才生效。 */
  if (Key->Inited == 0)
  {
    Key->Inited = 1;
    Key->HighLevelTime = (PinLevel != 0) ? 65534 : 0;       // 当前电平视为”已稳定很久“
    Key->LowLevelTime  = (PinLevel != 0) ? 0 : 65534;
    return;   //忽略了上电前就按下的情况
  }

  //高电平处理
  if (PinLevel != 0)
  {
    if (Key->HighLevelTime < 65534)  // 防止溢出
    {
      if (Key->HighLevelTime == 0)
      {
        // 上升沿触发（电平从低变高的瞬间）
        Key->RisingEdgeFlag = 1;
        Key->LastLowTime = Key->LowLevelTime;  // 记录上一次低电平持续时间
      }
      Key->HighLevelTime++;
    }
    Key->LowLevelTime = 0;  // 低电平计时清零
  }
  //低电平处理
  else
  {
    if (Key->LowLevelTime < 65534)  // 防止溢出
    {
      if (Key->LowLevelTime == 0)
      {
        // 下降沿触发（电平从高变低的瞬间）
        Key->FallingEdgeFlag = 1;
        Key->LastHighTime = Key->HighLevelTime;  // 记录上一次高电平持续时间
      }
      Key->LowLevelTime++;
    }
    Key->HighLevelTime = 0;  // 高电平计时清零
  }

  //消抖触发标志（电平稳定持续 JitterTime 后置1）
  if (Key->HighLevelTime == Key->JitterTime)
    Key->HighPressFlag = 1;  // 高电平消抖按下

  if (Key->LowLevelTime == Key->JitterTime)
    Key->LowPressFlag = 1;   // 低电平消抖按下
}