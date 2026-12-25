#include "InfraredCom.h"

/* 寄存器表在 MODBUS.c 里定义 */
extern volatile uint16_t Vreg_group[48];

static uint8_t ir_tx_buf[66];            /* 文本拷贝（最多 64 字节）+ '\r' '\n'，每个字节一帧 */
static volatile uint16_t ir_total = 0;   /* 总帧数 */
static volatile uint16_t ir_index = 0;   /* 当前发送到第几帧 */
static volatile uint8_t  ir_frame[4];    /* 当前帧：addr, ~addr, cmd, ~cmd */
static volatile uint8_t  ir_bit = 0;     /* 当前帧发到第几位（0..31，低位先发） */
volatile uint8_t  ir_state = IR_ST_IDLE;
static volatile uint16_t ir_ticks = 0;   /* 当前段剩余节拍数 */
static volatile uint16_t ir_frames_sent = 0;   /* 本次发送已发出的帧数 */

/* 取当前帧的第 bit 位（LSB first） */
static uint8_t IR_GetBit(uint8_t bit)
{
	return (ir_frame[bit >> 3] >> (bit & 0x07)) & 0x01u;
}

/* 装载一帧：地址 + 地址反码 + 字符 + 字符反码 */
static void IR_LoadFrame(uint8_t cmd)
{
	ir_frame[0] = IR_ADDR;
	ir_frame[1] = (uint8_t)(~IR_ADDR);
	ir_frame[2] = cmd;
	ir_frame[3] = (uint8_t)(~cmd);
	ir_bit = 0;
}

/* 打开载波并开始一个 bit 的 "载波 560us" 段 */
static void IR_BeginBit(void)
{
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, IR_CARRIER_ON_CCR);
	ir_ticks = IR_T_BIT_MARK;
	ir_state = IR_ST_BIT_MARK;
}

/* 运行时把 TIM2 改成 38kHz 载波：PSC=0，ARR=1894，CCR1=0 */
static void IR_HwInit(void)
{
	TIM_TypeDef *tim = htim2.Instance;

	tim->CR1 &= ~TIM_CR1_CEN;              /* 先停表 */
	tim->PSC  = 0;
	tim->ARR  = 1894;                      /* 72MHz/1895 = 37.995kHz */
	tim->CCR1 = 0;
	tim->CNT  = 0;
	tim->CCMR1 &= ~TIM_CCMR1_OC1PE;        /* 关闭 CCR1 预装载，改写立即生效 */
}

/* 启动发送：把 Vreg_group[0x00..0x1F] 的文本发出去（非阻塞）
 * 每个寄存器 16 位，按“低 8 位在前、高 8 位在后”拆成 2 个字节发送，
 * 32 个寄存器最多 64 字节文本。
 * 返回 1 = 已启动；0 = 正在发送中 或 文本为空 */
uint8_t IR_SendRegisters(void)
{
	uint16_t len;

	if (ir_state != IR_ST_IDLE)
		return 0;

	/* 取长度（字节）：按 低8位 -> 高8位 的顺序扫描，遇到 '\0' 即结束；找不到按 64 字节算 */
	len = 64;
	for (uint8_t i = 0; i < 32; i++)
	{
		if ((Vreg_group[i] & 0x00FF) == 0)
		{
			len = (uint16_t)i * 2;
			break;
		}
		if ((Vreg_group[i] >> 8) == 0)
		{
			len = (uint16_t)i * 2 + 1;
			break;
		}
	}
	if (len == 0)
		return 0;

	/* 先把文本拷贝到自己的缓冲里：原程序调用后马上会清空寄存器，这里必须留副本
	 * 字节顺序：寄存器 i 的低 8 位 = 第 2i 字节，高 8 位 = 第 2i+1 字节 */
	for (uint16_t i = 0; i < len; i++)
	{
		if (i & 1u)
			ir_tx_buf[i] = (uint8_t)(Vreg_group[i >> 1] >> 8);
		else
			ir_tx_buf[i] = (uint8_t)Vreg_group[i >> 1];
	}
	ir_tx_buf[len]     = '\r';
	ir_tx_buf[len + 1] = '\n';

	ir_total = (uint16_t)len + 2;
	ir_index = 0;
	ir_bit = 0;
	ir_frames_sent = 0;

	/* 引导码 9ms 载波 */
	ir_state = IR_ST_LEADER_MARK;
	ir_ticks = IR_T_LEADER_MARK;

	IR_HwInit();
	__HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, IR_CARRIER_ON_CCR);
	__HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	return 1;
}

uint8_t IR_IsBusy(void)
{
	return (ir_state != IR_ST_IDLE) ? 1u : 0u;
}

uint16_t IR_GetFrameCount(void)
{
	return ir_frames_sent;
}

/* TIM2 更新中断（每个载波周期进一次，约 38kHz）
 * 中断入口在 stm32f1xx_it.c 的 TIM2_IRQHandler -> HAL_TIM_IRQHandler(&htim2)，会走到这里 */
void Ir_tim2_update(void)
{
	if (ir_state == IR_ST_IDLE)
		return;
	if (--ir_ticks != 0u)
		return;

	switch (ir_state)
	{
	case IR_ST_LEADER_MARK:
		/* 9ms 载波结束 -> 4.5ms 静默 */
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, IR_CARRIER_OFF_CCR);
		ir_ticks = IR_T_LEADER_SPACE;
		ir_state = IR_ST_LEADER_SPACE;
		break;

	case IR_ST_LEADER_SPACE:
		/* 引导码结束 -> 装载本帧并开始第 0 位 */
		IR_LoadFrame(ir_tx_buf[ir_index]);
		IR_BeginBit();
		break;

	case IR_ST_BIT_MARK:
		/* 本位的 560us 载波结束 -> 按位值静默 560us / 1690us */
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, IR_CARRIER_OFF_CCR);
		ir_ticks = IR_GetBit(ir_bit) ? IR_T_BIT1_SPACE : IR_T_BIT0_SPACE;
		ir_state = IR_ST_BIT_SPACE;
		break;

	case IR_ST_BIT_SPACE:
		if (++ir_bit < 32u)
		{
			IR_BeginBit();
		}
		else
		{
			/* 32 位发完 -> 结束位 560us 载波 */
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, IR_CARRIER_ON_CCR);
			ir_ticks = IR_T_STOP_MARK;
			ir_state = IR_ST_STOP_MARK;
		}
		break;

	case IR_ST_STOP_MARK:
		/* 结束位发完 -> 帧间隔静默 */
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, IR_CARRIER_OFF_CCR);
		ir_frames_sent++;
		ir_index++;
		ir_ticks = IR_T_FRAME_GAP;
		ir_state = IR_ST_FRAME_GAP;
		break;

	case IR_ST_FRAME_GAP:
		if (ir_index < ir_total)
		{
			/* 下一帧的引导码 */
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, IR_CARRIER_ON_CCR);
			ir_ticks = IR_T_LEADER_MARK;
			ir_state = IR_ST_LEADER_MARK;
		}
		else
		{
			/* 全部发完：关中断、停 PWM，回到空闲 */
			__HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE);
			__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, IR_CARRIER_OFF_CCR);
			HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
			ir_state = IR_ST_IDLE;
		}
		break;

	default:
		ir_state = IR_ST_IDLE;
		break;
	}
}
