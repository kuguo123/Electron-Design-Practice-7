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
#define MASTER_SET_SINGLE_REG 0x06
#define MASTER_SET_HOLD_REG_SINGLE 0x0F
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

static uint8_t Rx_byte;
static uint8_t Rx_infoFrame_buf[256];
static uint8_t Tx_responseFrame_buf[256];
static volatile uint8_t Tx_responseFrame_len = 0;
static volatile uint16_t Rx_infoFrame_len = 0;
static volatile uint32_t Rx_LastByte_tick = 0;

//Virtual register
static volatile uint16_t Vreg_group[48];
/*
Struct:
0x00--0x1F	R/W	text
0x20	R/W	 text	bytes(1Byte)
0x21	R/W  Command
0x22	R		 Status
0x23	R		 Sent byte counter
0x24	R		 Last error status(Disabled)
0x25	R/W  Carrier freq(Disabled)
0x26--0x2F	Reserved
*/

#define VREG_MAXADDR 0x002F
#define VREG_RESERVED_START 0x0026

void InfoFrame_receive(void);
void ResponseFrame_Err(uint8_t Err_code);
uint8_t Is_InfoFrame_CRC_Err(uint8_t * InfoFrame, uint16_t len);
uint16_t InfoFrame_CRC_Calc(uint8_t * InfoFrame, uint16_t len);
void VregData_read(void);
void Vreg_Init(void);
void VregData_write_singleByte(void);
void Vreg_write_bytes(void);
uint8_t Is_write_data_invalid(uint8_t Func_code);

#endif
