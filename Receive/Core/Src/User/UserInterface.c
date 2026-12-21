#include "UserInterface.h"

void SysInit()
{
  UART_RXInit();    //初始化UART接收
  OLED_Clear();
  OLED_Init();      //初始化OLED
}
