#include "MODBUS.h"

//Function: Receive, check and execute InfoFrame from master. 
//Need DE Control
void InfoFrame_receive(void)
{
	if((HAL_GetTick() - Rx_LastByte_tick >= 2) && (HAL_GetTick() - Rx_LastByte_tick < 4))//Need to adjust tick
	{
		ResponseFrame_Err(0x00);//Need err code
	}
	else if(Rx_infoFrame_len > 0 && (HAL_GetTick() - Rx_LastByte_tick >= 4))
	{
		if(Rx_infoFrame_len < 4)
			ResponseFrame_Err(0x00);//Need err code
		else if(Is_InfoFrame_CRC_Err(Rx_infoFrame_buf, Rx_infoFrame_len))
			Rx_infoFrame_len = 0;//Abandon the frame
		else if(Rx_infoFrame_buf[0] != SLAVE_ADDR)
			Rx_infoFrame_len = 0;//Abandon the frame
		else
		{
			switch(Rx_infoFrame_buf[1])
			{
				case MASTER_GET_CUR_STATUS:
					VregData_read();
					break;
				case MASTER_WRITE_SINGLE_BYTE:
					VregData_write_singleByte();
					break;
				case MASTER_WRITE_BYTES:
					;
					break;
				default:
					ResponseFrame_Err(SLAVE_BAD_FUNC_CODE);
					break;
			}
		}
	}
	else
		;//Wait for next byte
}

//Function: Send error response frame
void ResponseFrame_Err(uint8_t Err_code)
{
	Tx_responseFrame_buf[0] = SLAVE_ADDR;
	Tx_responseFrame_buf[1] = 0x80 | Rx_infoFrame_buf[1];
	Tx_responseFrame_buf[2] = Err_code;
	
	uint16_t crc = InfoFrame_CRC_Calc(Tx_responseFrame_buf, 5);
	Tx_responseFrame_buf[3] = (uint8_t)crc >> 8;
	Tx_responseFrame_buf[4] = (uint8_t)crc;
	Tx_responseFrame_len = 5;
	HAL_UART_Transmit(&huart1, Tx_responseFrame_buf, Tx_responseFrame_len, 100);//Delay may be incorrect
	Tx_responseFrame_len = 0;
}

uint8_t Is_InfoFrame_CRC_Err(uint8_t * InfoFrame, uint16_t len)
{
	if(InfoFrame_CRC_Calc(InfoFrame, len) == (uint16_t)((InfoFrame[len-2] << 8) | InfoFrame[len-1]))
		return 0;
	else
		return 1;
}

//Function: CRC16 Check
//Need validation
uint16_t InfoFrame_CRC_Calc(uint8_t * InfoFrame, uint16_t len)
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

//Function: Read pointed data and send them to master. 
//Need DE control
void VregData_read(void)
{
	//Check length
	if(Rx_infoFrame_len != 8)
	{
		ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
	}
	else
	{
		uint16_t Vreg_St = ((uint16_t)Rx_infoFrame_buf[2] << 8) | Rx_infoFrame_buf[3];
		uint16_t Vreg_End = Vreg_St + ((uint16_t)(Rx_infoFrame_buf[4] << 8) | Rx_infoFrame_buf[5]) - 1;
		//Check register address
		if(Vreg_St > Vreg_MaxAddr || Vreg_End > Vreg_MaxAddr)
			ResponseFrame_Err(SLAVE_ILLEGAL_REG_ADDR);
		else
		{
			Tx_responseFrame_buf[0] = SLAVE_ADDR;
			Tx_responseFrame_buf[1] = MASTER_GET_CUR_STATUS;
			Tx_responseFrame_buf[2] = Vreg_End - Vreg_St + 1;
			//Load register data to Tx
			for(uint8_t cnt = 0; cnt < Vreg_End - Vreg_St + 1; cnt++)
			{
				Tx_responseFrame_buf[3 + cnt*2] = 0;
				Tx_responseFrame_buf[3 + cnt*2 + 1] = (uint8_t)Vreg_group[Vreg_St + cnt];
			}
			Tx_responseFrame_len = (Vreg_End-Vreg_St+1)*2 + 3;
			//Set CRC16
			uint16_t crc = InfoFrame_CRC_Calc(Tx_responseFrame_buf, Tx_responseFrame_len);
			Tx_responseFrame_buf[Vreg_End + 1] = (uint8_t)(crc >> 8);
			Tx_responseFrame_buf[Vreg_End + 2] = (uint8_t)crc;
			Tx_responseFrame_len += 2;
			
			HAL_UART_Transmit(&huart1, Tx_responseFrame_buf, Tx_responseFrame_len, 100);//Delay may be incorrect
			Tx_responseFrame_len = 0;
		}
	}
}

//Function: Write a byte
void VregData_write_singleByte(void)
{
	//Check length
	if(Rx_infoFrame_len != 11)
	{
		ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
	}
	else
	{
		uint16_t Vreg_addr = ((uint16_t)Rx_infoFrame_buf[2] << 8) | Rx_infoFrame_buf[3];
		//Check register address
		if(Vreg_addr > Vreg_MaxAddr)
			ResponseFrame_Err(SLAVE_ILLEGAL_REG_ADDR);
		else
		{
			//Modify data
			Vreg_group[Vreg_addr] = (uint16_t)(((uint16_t)Rx_infoFrame_buf[4] << 8) | Rx_infoFrame_buf[5]);
			
			Tx_responseFrame_buf[0] = SLAVE_ADDR;
			Tx_responseFrame_buf[1] = MASTER_WRITE_SINGLE_BYTE;
			Tx_responseFrame_buf[2] = 0;
			Tx_responseFrame_buf[3] = Rx_infoFrame_buf[3];
			//Load register data to Tx
			Tx_responseFrame_buf[4] = (uint8_t)(Vreg_group[(uint8_t)Vreg_addr] >> 8);
			Tx_responseFrame_buf[5] = (uint8_t)Vreg_group[(uint8_t)Vreg_addr];
			//Set CRC16
			uint16_t crc = InfoFrame_CRC_Calc(Tx_responseFrame_buf, Tx_responseFrame_len);
			Tx_responseFrame_buf[6] = (uint8_t)(crc >> 8);
			Tx_responseFrame_buf[7] = (uint8_t)crc;
			Tx_responseFrame_len = 8;
			
			HAL_UART_Transmit(&huart1, Tx_responseFrame_buf, Tx_responseFrame_len, 100);//Delay may be incorrect
			Tx_responseFrame_len = 0;
		}
	}
}

//Function: Write data
//Working
void Vreg_write_bytes(void)
{
	//Check length
	if(Rx_infoFrame_len != 13)
	{
		ResponseFrame_Err(SLAVE_ILLEGAL_VALUE);
	}
	else
	{
		;
	}
}