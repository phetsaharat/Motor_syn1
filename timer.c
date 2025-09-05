#include "timer.h"

// Common Prescale: 1 tick = 1us (assuming 30 MHz PCLK)
#define TIMER_PRESCALE 29

void Timer0_Init(uint32_t interval_us) {
    LPC_SC->PCONP |= (1 << 1);                 // Power up Timer0
    LPC_SC->PCLKSEL0 &= ~(3 << 2);             // PCLK for Timer0 = CCLK/4 (bit 2-3 = 00)

    LPC_TIM0->CTCR = 0x0;
    LPC_TIM0->PR = TIMER_PRESCALE;
    LPC_TIM0->MR0 = interval_us;
    LPC_TIM0->MCR = (1 << 0) | (1 << 1);       // Interrupt & Reset on MR0
    LPC_TIM0->TCR = (1 << 1);                  // Reset Timer
    NVIC_SetPriority(TIMER0_IRQn, 0);
    NVIC_EnableIRQ(TIMER0_IRQn);               // Enable Timer0 IRQ
    LPC_TIM0->TCR = 1;                         // Enable Timer
}

void Timer1_Init(uint32_t interval_us) {
    LPC_SC->PCONP |= (1 << 2);                 // Power up Timer1
    LPC_SC->PCLKSEL0 &= ~(3 << 4);             // PCLK for Timer1 = CCLK/4 (bit 4-5 = 00)

    LPC_TIM1->CTCR = 0x0;
    LPC_TIM1->PR = TIMER_PRESCALE;
    LPC_TIM1->MR0 = interval_us;
    LPC_TIM1->MCR = (1 << 0) | (1 << 1);       // Interrupt & Reset on MR0
    LPC_TIM1->TCR = (1 << 1);                  // Reset Timer
    NVIC_SetPriority(TIMER1_IRQn, 0);
    NVIC_EnableIRQ(TIMER1_IRQn);               // ? Correct IRQ
    LPC_TIM1->TCR = 1;                         // Enable Timer
}

void Timer2_Init(uint32_t interval_us) {
    LPC_SC->PCONP |= (1 << 22);                // Enable Timer2
    LPC_SC->PCLKSEL1 &= ~(3 << 12);            // PCLK for Timer2 = CCLK/4 (bit 12-13 = 00)

    LPC_TIM2->CTCR = 0x0;
    LPC_TIM2->PR = TIMER_PRESCALE;
    LPC_TIM2->MR0 = interval_us;
    LPC_TIM2->MCR = (1 << 0) | (1 << 1);
    LPC_TIM2->TCR = (1 << 1);
    NVIC_SetPriority(TIMER2_IRQn, 0);
    NVIC_EnableIRQ(TIMER2_IRQn);
    LPC_TIM2->TCR = 1;
}

void Timer3_Init(uint32_t interval_us) {
    LPC_SC->PCONP |= (1 << 23);                // Enable Timer3
    LPC_SC->PCLKSEL1 &= ~(3 << 14);            // PCLK for Timer3 = CCLK/4 (bit 14-15 = 00)

    LPC_TIM3->CTCR = 0x0;
    LPC_TIM3->PR = TIMER_PRESCALE;
    LPC_TIM3->MR0 = interval_us;
    LPC_TIM3->MCR = (1 << 0) | (1 << 1);
    LPC_TIM3->TCR = (1 << 1);
    NVIC_SetPriority(TIMER3_IRQn, 0);
    NVIC_EnableIRQ(TIMER3_IRQn);
    LPC_TIM3->TCR = 1;
}
