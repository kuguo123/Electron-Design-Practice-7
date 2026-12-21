#ifndef RECEIVER_H
#define RECEIVER_H

#include "main.h"
#include <stdint.h>

#define NEC_ADDRESS   (0X67U)

extern volatile uint8_t captured;
extern volatile uint32_t nec_data;

#endif  /*RECEIVER_H*/