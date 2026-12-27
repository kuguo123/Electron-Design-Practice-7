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
extern volatile uint8_t  nec_err_state;
extern volatile uint16_t nec_err_high, nec_err_low;
extern volatile uint32_t nec_err_leader_count, nec_err_high_count, nec_err_low_count;
extern volatile uint32_t nec_queue_drop_count;

void Receiver_IdleCheck(void);
uint8_t Receiver_GetFrame(uint32_t *raw);

#endif  /*RECEIVER_H*/