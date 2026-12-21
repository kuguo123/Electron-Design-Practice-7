#include "MODBUS.h"

void InfoFrame_receive(void)
{
	if((HAL_GetTick() - Rx_LastByte_tick >= 2) && (HAL_GetTick() - Rx_LastByte_tick < 4))
	{
		ResponseFrame_Err(0x00);//Need Code
	}
	else if(Rx_infoFrame_len > 0 && (HAL_GetTick() - Rx_LastByte_tick >= 4))
	{
		if(Rx_infoFrame_len < 4)
			ResponseFrame_Err(0x00);//Need Code
		else if(InfoFrame_CRC_Check(Rx_infoFrame_buf, Rx_infoFrame_len))
			Rx_infoFrame_len = 0;//Abandon the frame
		else if(Rx_infoFrame_buf[0] != CURRENT_ADDR)
			ResponseFrame_Err(FRAME_ADDR_INCORRENT);
		else
		{
			switch(Rx_infoFrame_buf[1])
			{
				case FRAME_READ_HOLD_REG:
					;
					break;
				case FRAME_READ_IN_REG:
					;
					break;
				case FRAME_SET_HOLD_REG_SINGLE:
					;
					break;
				case FRAME_SET_HOLD_REG_MUTI:
					;
					break;
				default:
					ResponseFrame_Err(FRAME_BAD_FUNC_CODE);
			}
		}
	}
	else
		;//do nothing
}

void ResponseFrame_Err(uint8_t Err_code)
{
		Tx_responseFrame_buf[0] = CURRENT_ADDR;
		Tx_responseFrame_buf[1] = 0x80 & Rx_infoFrame_buf[1];
		Tx_responseFrame_buf[2] = Err_code;
	
		uint16_t crc = InfoFrame_CRC_Calc(Tx_responseFrame_buf, 5);
		Tx_responseFrame_buf[3] = (uint8_t)crc;
		Tx_responseFrame_buf[4] = (uint8_t)crc >> 8;
	
}

uint8_t InfoFrame_CRC_Check(uint8_t * InfoFrame, uint16_t len)
{
	if(InfoFrame_CRC_Calc(InfoFrame, len) == (uint16_t)((InfoFrame[len-2] << 8) | InfoFrame[len-1]))
		return 0;
	else
		return 1;
}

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