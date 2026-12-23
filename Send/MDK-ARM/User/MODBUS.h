#ifndef __MODBUS_H__
#define __MODBUS_H__

#include "main.h"
#include "usart.h"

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
#define MASTER_WRITE_SINGLE_BYTE 0x06
#define MASTER_WRITE_BYTES 0x10
#endif

#ifdef __ENABLE_RECEIVE_FUNC_CODE__
#define MASTER_READ_DATA 0x03
#define MASTER_CLEAR_SCREEN 0x06
#endif

//Error code
#define SLAVE_BAD_FUNC_CODE 0x01
#define SLAVE_FATAL_ERR 0x04
#define SLAVE_ILLEGAL_REG_ADDR 0x02
#define SLAVE_ILLEGAL_VALUE 0x03
#define SLAVE_VALUE_OVERFLOW 0x03
#define SLAVE_BUSY 0x06

#define VREG_MAXADDR 0x002F
#define VREG_RESERVED_START 0x0026

extern volatile uint8_t Is_Tx_Busying;

void InfoFrame_receive(void);
void ResponseFrame_Err(uint8_t Err_code);
uint8_t Is_InfoFrame_CRC_Err(volatile uint8_t * InfoFrame, uint16_t len);
uint16_t InfoFrame_CRC_Calc(volatile uint8_t * InfoFrame, uint16_t len);
void VregData_read(void);
void Vreg_Init(void);
void VregData_write_singleByte(void);
void Vreg_write_bytes(void);
uint8_t Is_write_Vreg_invalid(uint8_t Func_code);
uint16_t Rx_RTU_interval(uint16_t Current_RTU_time, uint16_t Last_RTU_time);

#endif
