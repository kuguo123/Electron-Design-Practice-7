#include "MODBUS.h"
#include "InfraredCom.h"

extern volatile uint8_t Is_Tx_Busying;
extern volatile uint8_t Is_Rx_infoFrame_finished;

uint8_t Rx_byte;
volatile uint8_t Rx_infoFrame_buf[256];
uint8_t Tx_responseFrame_buf[256];
volatile uint8_t Tx_responseFrame_len = 0;
volatile uint16_t Rx_infoFrame_len = 0;
volatile uint16_t Rx_LastRTU_time = 0;

//Virtual register
volatile uint16_t Vreg_group[48];
/*
Struct:
0x00--0x1F	R/W	text
0x20	R/W	 text	bytes(1Byte)
0x21	R/W  Command
0x22	R		 Status
0x23	R		 Sent frame counter
0x24	R		 Last error status(Disabled)
0x25	R/W  Carrier freq(Disabled)
0x26--0x2F	Reserved
*/

//Function: Receive, check and execute InfoFrame from master. 
//Need DE Control
void InfoFrame_receive(void)
{
	// Check send process.
	if (Vreg_group[0x22] == 1 && !IR_IsBusy())
	{
    Vreg_group[0x23] = IR_GetFrameCount();
    Vreg_group[0x22] = 0;
	}	
	//Send task detect
	switch(Vreg_group[0x21])
	{
		case 0:
			break;
		case 1:	
			//Check blank string
			if(Vreg_group[0] == '\0')
			{
				Vreg_group[0x22] = 2;
				Vreg_group[0x24] = 1;
				Vreg_group[0x21] = 0;
				break;
			}
			//Working
			Vreg_group[0x22] = 1;
			//Scan text bytes
			Vreg_group[0x20] = 32;
			for(uint8_t cnt = 0; cnt < 0x20; cnt++)
			{
				if(Vreg_group[cnt] == '\0')
				{
					Vreg_group[0x20] = cnt;
					break;
				}
			}
			//Send to receiver
			if(!IR_SendRegisters())
			{
				Vreg_group[0x22] = 2;
				Vreg_group[0x24] = 1;
			}
			else
			{
				Vreg_group[0x22] = 1;
				for(uint8_t cnt = 0; cnt <= 0x1F; cnt++)
					Vreg_group[cnt] = 0;
			}	
			//Finish
			Vreg_group[0x21] = 0;
			break;
		case 2:
			//Working
			Vreg_group[0x22] = 1;
			//Delete text and count
			for(uint8_t cnt = 0; cnt <= 0x1F; cnt++)
				Vreg_group[cnt] = 0;
			Vreg_group[0x24] = 0;
			Vreg_group[0x22] = 0;
			Vreg_group[0x21] = 0;
			break;
		default:
			Vreg_group[0x22] = 2;
			Vreg_group[0x24] = 2;
			Vreg_group[0x21] = 0;
			break;
	}
		
	//Modified
	if(Is_Rx_infoFrame_finished)
	{
		//Check infoFrame completivity. 
		if(Is_InfoFrame_CRC_Err(Rx_infoFrame_buf, Rx_infoFrame_len))
			;
		else if(Rx_infoFrame_buf[0] != SLAVE_ADDR && Rx_infoFrame_buf[0] != 0x00)
			;
		//Conduct function. 
		else
			switch(Rx_infoFrame_buf[1])
			{
				case MASTER_GET_CUR_STATUS:
					//It ignores broadcast infoFrame
					if(Rx_infoFrame_buf[0])
						VregData_read();
					break;
				case MASTER_WRITE_WORD:
					Vreg_write_word();
					break;
				case MASTER_WRITE_DATA:
					Vreg_write_data();
					break;
				default:
					ResponseFrame_Err(SLAVE_ILLEGAL_FUNC_CODE);
					break;
			}
		Rx_infoFrame_len = 0;
		Is_Rx_infoFrame_finished = 0;
	}
}

//Function: Send error response frame
void ResponseFrame_Err(uint8_t Err_code)
{
	//Ignore broadcast message
	if(Rx_infoFrame_buf[0])
	{
		uint32_t Wait_Start = HAL_GetTick();
		while(Is_Tx_Busying)
			if(HAL_GetTick() - Wait_Start >= 200)
			{
				(void)HAL_UART_AbortTransmit(&huart1);
				Is_Tx_Busying = 0;
				break;
			}
		
		//Set Err code
		Tx_responseFrame_buf[0] = SLAVE_ADDR;
		Tx_responseFrame_buf[1] = 0x80 | Rx_infoFrame_buf[1];
		Tx_responseFrame_buf[2] = Err_code;
		
		//Set CRC16 and send the frame
		uint16_t crc = InfoFrame_CRC_Calc(Tx_responseFrame_buf, 3);
		Tx_responseFrame_buf[3] = (uint8_t)crc;
		Tx_responseFrame_buf[4] = (uint8_t)(crc >> 8);
		Tx_responseFrame_len = 5;
		if(HAL_UART_Transmit_IT(&huart1, Tx_responseFrame_buf, Tx_responseFrame_len) == HAL_OK)
			Is_Tx_Busying = 1;
		Tx_responseFrame_len = 0;
	}
}

//Function: Conduct CRC16 check
uint8_t Is_InfoFrame_CRC_Err(volatile uint8_t * InfoFrame, uint16_t len)
{
	
	if(InfoFrame_CRC_Calc(InfoFrame, len-2) == (uint16_t)((InfoFrame[len-1] << 8) | InfoFrame[len-2]))
		return 0;
	else
		return 1;
}

//Function: CRC16 Calc
uint16_t InfoFrame_CRC_Calc(volatile uint8_t * InfoFrame, uint16_t len)
{
  uint16_t crc = 0xFFFF;

  for (uint16_t i = 0; i < len; i++)
  {
    crc ^= InfoFrame[i];

    for (uint8_t j = 0; j < 8; j++)
    {
      if (crc & 0x0001)
      {
        crc = (uint16_t)((crc >> 1) ^ 0xA001);
      }
      else
      {
        crc >>= 1;
      }
    }
  }
	return crc;
}

void Vreg_Init(void)
{
	for(uint8_t cnt = 0; cnt < 48;cnt++)
		Vreg_group[cnt] = 0;
}

//Function: Read pointed data and send them to master. (0x03)
//Need DE control
void VregData_read(void)
{
	//Check length
	if(Rx_infoFrame_len != 8 || (!Rx_infoFrame_buf[5]))
	{
		ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
	}
	else
	{
		//Check register address
		if(Rx_infoFrame_buf[2] || Rx_infoFrame_buf[4])
		{
			ResponseFrame_Err(SLAVE_ILLEGAL_REG_ADDR);
		}
		else
		{
			uint16_t Vreg_St = Rx_infoFrame_buf[3];
			uint16_t Vreg_End = Vreg_St + Rx_infoFrame_buf[5] - 1;
			//Check register address    
			if(Vreg_St > VREG_MAXADDR || Vreg_End > VREG_MAXADDR)
				ResponseFrame_Err(SLAVE_ILLEGAL_REG_ADDR);
			//Send data to master
			else
			{
				uint32_t Wait_Start = HAL_GetTick();
				while(Is_Tx_Busying)
					if(HAL_GetTick() - Wait_Start >= 200)
					{
						(void)HAL_UART_AbortTransmit(&huart1);
						Is_Tx_Busying = 0;
						break;
					}
				
				Tx_responseFrame_buf[0] = SLAVE_ADDR;
				Tx_responseFrame_buf[1] = MASTER_GET_CUR_STATUS;
				Tx_responseFrame_buf[2] = 2*(Vreg_End - Vreg_St + 1);
				//Load register data to Tx
				for(uint8_t cnt = 0; cnt < Vreg_End - Vreg_St + 1; cnt++)
				{
					Tx_responseFrame_buf[3 + cnt*2] = (uint8_t)(Vreg_group[Vreg_St + cnt] >> 8);
					Tx_responseFrame_buf[3 + cnt*2 + 1] = (uint8_t)Vreg_group[Vreg_St + cnt];
				}
				Tx_responseFrame_len = (Vreg_End-Vreg_St+1)*2 + 3;
				//Set CRC16
				uint16_t crc = InfoFrame_CRC_Calc(Tx_responseFrame_buf, Tx_responseFrame_len);
				Tx_responseFrame_buf[Tx_responseFrame_len] = (uint8_t)crc;
				Tx_responseFrame_buf[Tx_responseFrame_len + 1] = (uint8_t)(crc >> 8);
				Tx_responseFrame_len += 2;
				
				if(HAL_UART_Transmit_IT(&huart1, Tx_responseFrame_buf, Tx_responseFrame_len) == HAL_OK)
					Is_Tx_Busying = 1;
				Tx_responseFrame_len = 0;
			}
		}
	}
}

//Function: Write a byte(0x06)
void Vreg_write_word(void)
{
	if(Vreg_group[0x22] == 1)
		ResponseFrame_Err(SLAVE_BUSY);	
	//Check length
	else if(Rx_infoFrame_len != 8)
	{
		ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
	}
	else
	{
		uint16_t Vreg_addr = ((uint16_t)Rx_infoFrame_buf[2] << 8) | Rx_infoFrame_buf[3];
		
		//Modified
		if(Rx_infoFrame_buf[2])
			ResponseFrame_Err(SLAVE_ILLEGAL_REG_ADDR);
		else if(Is_write_Vreg_invalid() == 1)
			ResponseFrame_Err(SLAVE_ILLEGAL_REG_ADDR);
		else if(Is_write_Vreg_invalid() == 2)
			ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
		else
		{
			//Write a word
			Vreg_group[Vreg_addr] = ((uint16_t)(Rx_infoFrame_buf[4]) << 8) | Rx_infoFrame_buf[5];
			
			if(Rx_infoFrame_buf[0])
			{
				uint32_t Wait_Start = HAL_GetTick();
				while(Is_Tx_Busying)
					if(HAL_GetTick() - Wait_Start >= 200)
					{
						(void)HAL_UART_AbortTransmit(&huart1);
						Is_Tx_Busying = 0;
						break;
					}
				
				Tx_responseFrame_buf[0] = SLAVE_ADDR;
				Tx_responseFrame_buf[1] = MASTER_WRITE_WORD;
				Tx_responseFrame_buf[2] = 0;
				Tx_responseFrame_buf[3] = Rx_infoFrame_buf[3];
				//Load register data to Tx
				Tx_responseFrame_buf[4] = (uint8_t)(Vreg_group[(uint8_t)Vreg_addr] >> 8);
				Tx_responseFrame_buf[5] = (uint8_t)Vreg_group[(uint8_t)Vreg_addr];
				//Set CRC16
				uint16_t crc = InfoFrame_CRC_Calc(Tx_responseFrame_buf, 6);
				Tx_responseFrame_buf[6] = (uint8_t)crc;
				Tx_responseFrame_buf[7] = (uint8_t)(crc >> 8);
				Tx_responseFrame_len = 8;
				
				if(HAL_UART_Transmit_IT(&huart1, Tx_responseFrame_buf, Tx_responseFrame_len) == HAL_OK)
					Is_Tx_Busying = 1;
				Tx_responseFrame_len = 0;
			}
		}
	}
}

//Function: Write data(0x10)
void Vreg_write_data(void)
{
	if(Vreg_group[0x22] == 1)
		ResponseFrame_Err(SLAVE_BUSY);	
	//Check length/quantity
	else if(Rx_infoFrame_buf[2])
		ResponseFrame_Err(SLAVE_ILLEGAL_REG_ADDR);
	else if(!Rx_infoFrame_buf[5] || Rx_infoFrame_buf[4])
		ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
	else if(Rx_infoFrame_len != 9 + Rx_infoFrame_buf[6] || !Rx_infoFrame_buf[6])
		ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
	else
	{
		uint16_t Vreg_St = Rx_infoFrame_buf[3];
		uint16_t Vreg_End = Vreg_St + Rx_infoFrame_buf[5] - 1;
		//Check register address and data
		if(Vreg_St == Vreg_End && Vreg_St == 0x21)
		{
			if(Rx_infoFrame_buf[7])
			{
				ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
				return;
			}
			else if(!(Rx_infoFrame_buf[8] == 1 || Rx_infoFrame_buf[8] == 2))
			{
				ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
				return;
			}
		}
		if(((Vreg_End & 0xFF00) || Vreg_End >= 0x20) && !(Vreg_St == Vreg_End && Vreg_St == 0x21))
		{
				ResponseFrame_Err(SLAVE_ILLEGAL_REG_ADDR);
		}
		else if(Rx_infoFrame_buf[6] != 2*(Vreg_End - Vreg_St + 1))
			ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
		else
		{
			//Write data
			for(uint8_t cnt = 0;cnt < Vreg_End - Vreg_St + 1;cnt++)
			{
				Vreg_group[Vreg_St + cnt] = ((uint16_t)(Rx_infoFrame_buf[7 + cnt*2] << 8)) | Rx_infoFrame_buf[7 + cnt*2 + 1];
			}
			
			//Response
			if(Rx_infoFrame_buf[0])
			{
				uint32_t Wait_Start = HAL_GetTick();
				while(Is_Tx_Busying)
					if(HAL_GetTick() - Wait_Start >= 200)
					{
						(void)HAL_UART_AbortTransmit(&huart1);
						Is_Tx_Busying = 0;
						break;
					}
					
				Tx_responseFrame_buf[0] = SLAVE_ADDR;
				Tx_responseFrame_buf[1] = MASTER_WRITE_DATA;
				Tx_responseFrame_buf[2] = 0;
				Tx_responseFrame_buf[3] = (uint8_t)Vreg_St;
				Tx_responseFrame_buf[4] = 0;
				Tx_responseFrame_buf[5] = (uint8_t)(Vreg_End - Vreg_St + 1);
				//Set CRC16
				uint16_t crc = InfoFrame_CRC_Calc(Tx_responseFrame_buf, 6);
				Tx_responseFrame_buf[6] = (uint8_t)crc;
				Tx_responseFrame_buf[7] = (uint8_t)(crc >> 8);
				Tx_responseFrame_len = 8;
					
				if(HAL_UART_Transmit_IT(&huart1, Tx_responseFrame_buf, Tx_responseFrame_len) == HAL_OK)
					Is_Tx_Busying = 1;
				Tx_responseFrame_len = 0;
			}
		}
	}
}

//Function: check cmd
uint8_t Is_write_Vreg_invalid(void)
{
	if(Rx_infoFrame_buf[3] >= 0x20 && Rx_infoFrame_buf[3] != 0x21)	
		return 1;
	else if(Rx_infoFrame_buf[3] == 0x21)
	{
		if(Rx_infoFrame_buf[4] || (!(Rx_infoFrame_buf[5] == 1 || Rx_infoFrame_buf[5] == 2)))
			return 2;
		else 
			return 0;
	}
	else
		return 0;
}

//
//TIM3: count 1 per T0.01
uint16_t Rx_RTU_interval(uint16_t Current_RTU_time, uint16_t Last_RTU_time)
{
	if(Current_RTU_time >= Last_RTU_time)
		return Current_RTU_time - Last_RTU_time;
	else
		return 65536 - Last_RTU_time + Current_RTU_time;//Result overflow? That's not my fault. 
}
