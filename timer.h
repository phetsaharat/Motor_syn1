#ifndef __TIMER_H__
#define __TIMER_H__

#include "LPC17xx.h"

void Timer0_Init(uint32_t interval_us);
void Timer1_Init(uint32_t interval_us);
void Timer2_Init(uint32_t interval_us);
void Timer3_Init(uint32_t interval_us);

#endif
