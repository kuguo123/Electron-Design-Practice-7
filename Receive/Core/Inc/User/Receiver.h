#ifndef RECEIVER_H
#define RECEIVER_H

#include "main.h"
#include <stdint.h>

#define NEC_ADDRESS   (0X67U)

extern volatile uint8_t captured;
extern volatile uint32_t nec_data;
extern volatile uint16_t nec_dbg_high, nec_dbg_low;
extern volatile uint32_t nec_err_count;
extern volatile uint32_t nec_capture_count;
extern volatile uint32_t nec_frame_count;

void Receiver_IdleCheck(void);

#endif  /*RECEIVER_H*/