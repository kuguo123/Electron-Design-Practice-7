#ifndef USERINTERFACE_H
#define USERINTERFACE_H

#include "main.h"
#include "UART_Commu.h"
#include "oled.h"
#include "Button.h"

#define NEC_BUFFER_LENGTH   128

void SysInit(void);
void Receiver_Process(void);
void OLED_Process(void);
void UART_Process(void);

#endif  /*USERINTERFACE_H*/