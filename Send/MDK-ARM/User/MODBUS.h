#ifndef __MODBUS_H__
#define __MODBUS_H__
#endif

#include "main.h"

#define CURRENT_ADDR 0x00

#define FRAME_READ_HOLD_REG 0x03
#define FRAME_READ_IN_REG 0x04
#define FRAME_SET_HOLD_REG_SINGLE 0x0F
#define FRAME_SET_HOLD_REG_MUTI 0x10

#define FRAME_ADDR_INCORRENT 0x02
#define FRAME_BAD_FUNC_CODE 0x01
#define FRAME_FATAL_ERR 0x04

void InfoFrame_receive(void);
void ResponseFrame_Err(uint8_t Err_code);
uint8_t InfoFrame_CRC_Check(uint8_t * InfoFrame, uint16_t len);
uint16_t InfoFrame_CRC_Calc(uint8_t * InfoFrame, uint16_t len);
