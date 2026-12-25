#ifndef __INFRAREDCOM_H__
#define __INFRAREDCOM_H__

#include "main.h"
#include "tim.h"

/*
 * 独立的红外发送模块（不依赖、不修改 MODBUS.c / main.c / tim.c）
 *
 * 用法：只调一个函数  IR_SendRegisters();
 *   它会把 Vreg_group[0x00..0x1F] 里的文本发出去：每个寄存器 16 位，
 *   按“低 8 位在前、高 8 位在后”拆成 2 个字节（以 '\0' 结尾，最长 64 字节）
 *   每个字节发一帧，最后再发 '\r'、'\n' 两帧作为结束符。
 *
 * 硬件：TIM2_CH1 / PA0，38kHz 载波。
 *   TIM2 时钟 72MHz，本模块在运行时自行把 TIM2 改成 PSC=0、ARR=1894：
 *   72MHz/1895 = 37.995kHz，一个节拍 ≈ 26.32us
 *   9ms->342拍  4.5ms->171拍  560us->21拍  1690us->64拍  20ms->760拍
 *
 * 帧结构（NEC，32 位，低位先发）：
 *   引导码(载波 9ms + 静默 4.5ms)
 *   + 地址 0x67 + 地址反码 0x98
 *   + 字符字节 + 字符反码
 *   + 结束位(载波 560us)
 *   每一位 = 载波 560us + 静默(0:560us / 1:1690us)
 *
 * 发送由 TIM2 更新中断（约 38kHz 一次）推进，函数立即返回，不阻塞主循环。
 */

#define IR_ADDR               0x67u

/* 载波开关：CCR = ON 时 PA0 输出 38kHz 方波；CCR = OFF 时 PA0 恒低 */
#define IR_CARRIER_ON_CCR     947u
#define IR_CARRIER_OFF_CCR    0u

/* 各段时长（TIM2 节拍数） */
#define IR_T_LEADER_MARK      342u
#define IR_T_LEADER_SPACE     171u
#define IR_T_BIT_MARK         21u
#define IR_T_BIT0_SPACE       21u
#define IR_T_BIT1_SPACE       64u
#define IR_T_STOP_MARK        21u
#define IR_T_FRAME_GAP        760u

typedef enum
{
	IR_ST_IDLE = 0,
	IR_ST_LEADER_MARK,
	IR_ST_LEADER_SPACE,
	IR_ST_BIT_MARK,
	IR_ST_BIT_SPACE,
	IR_ST_STOP_MARK,
	IR_ST_FRAME_GAP
} IR_State_t;

uint8_t  IR_SendRegisters(void);   /* 1=启动成功，0=正在发/空串 */
uint8_t  IR_IsBusy(void);          /* 1=还在发送 */
uint16_t IR_GetFrameCount(void);   /* 本次已发出的帧数 */
void Ir_tim2_update(void);

#endif
