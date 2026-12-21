#ifndef BUTTON_H
#define BUTTON_H

#include <stdint.h>
#include <stddef.h>

/**
  * @brief 按键状态结构体（非阻塞式按键检测）
  * @note  需在1ms定时中断中调用 Key_Scan() 进行扫描
  * @note  用户使用标志位后需手动清零
  */
typedef struct
{
  uint8_t Inited;             // 首次扫描标志：0=尚未同步初始电平（上电或 Key_Init 后为0，Key_Scan 自动置1）

  uint16_t JitterTime;        // 消抖时间（单位：ms），绝对不能填0
  uint16_t HighLevelTime;     // 当前高电平持续时间（单位：ms）
  uint16_t LowLevelTime;      // 当前低电平持续时间（单位：ms）

  uint8_t HighPressFlag;      // 高电平按下标志，可以保证只触发1次（电平稳定后置1，用户手动清零）
  uint8_t LowPressFlag;       // 低电平按下标志，可以保证只触发1次（电平稳定后置1，用户手动清零）

  uint16_t LastHighTime;      // 上一次高电平持续时间（单位：ms，用户手动清零）
  uint16_t LastLowTime;       // 上一次低电平持续时间（单位：ms，用户手动清零）

  uint8_t RisingEdgeFlag;     // 上升沿标志（跳变瞬间置1，用户手动清零）
  uint8_t FallingEdgeFlag;    // 下降沿标志（跳变瞬间置1，用户手动清零）
} Key_TypeDef;

void Key_Init(Key_TypeDef* Key, uint16_t JitterTime);
void Key_Scan(Key_TypeDef* Key, uint8_t PinLevel);

#endif /* BUTTON_H */