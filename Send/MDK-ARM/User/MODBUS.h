#ifndef __MODBUS_H__
#define __MODBUS_H__

#include "main.h"
#include "usart.h"
#include "InfraredCom.h"

#define SLAVE_ADDR 0x01

//Select function code
#define __ENABLE_SEND_FUNC_CODE__

//Function code
#ifdef __ENABLE_STD_FUNC_CODE__
#define MASTER_READ_HOLD_REG 0x03
#define MASTER_READ_IN_REG 0x04
#define MASTER_SET_HOLD_REG_SINGLE 0x06
#define MASTER_SET_HOLD_REG_MUTI 0x10
#endif

#ifdef __ENABLE_SEND_FUNC_CODE__
#define MASTER_GET_CUR_STATUS 0x03
#define MASTER_WRITE_WORD 0x06
#define MASTER_WRITE_DATA 0x10
#endif

//Error code
#define SLAVE_ILLEGAL_FUNC_CODE 0x01
#define SLAVE_INTERNAL_ERR 0x04
#define SLAVE_ILLEGAL_REG_ADDR 0x02
#define SLAVE_ILLEGAL_VALUE 0x03
#define SLAVE_VALUE_OVERFLOW 0x03
#define SLAVE_BUSY 0x06

#define VREG_MAXADDR 0x002F
#define VREG_RESERVED_START 0x0026

//Modified


void InfoFrame_receive(void);
void ResponseFrame_Err(uint8_t Err_code);
uint8_t Is_InfoFrame_CRC_Err(volatile uint8_t * InfoFrame, uint16_t len);
uint16_t InfoFrame_CRC_Calc(volatile uint8_t * InfoFrame, uint16_t len);
void VregData_read(void);
void Vreg_Init(void);
void Vreg_write_word(void);
void Vreg_write_data(void);
uint8_t Is_write_Vreg_invalid(void);
uint16_t Rx_RTU_interval(uint16_t Current_RTU_time, uint16_t Last_RTU_time);

#endif
