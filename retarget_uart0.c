#include <stdio.h>
#include "LPC17xx.h"

// ===== UART0 init: 115200 8N1 (TXD0=P0.2, RXD0=P0.3) =====
static void UART0_Init(uint32_t baudrate) {
    LPC_SC->PCONP |= (1 << 3);                 // Power UART0
    LPC_SC->PCLKSEL0 &= ~(3 << 6);             // PCLK = CCLK/4 (default)
    // Pin select: P0.2 TXD0, P0.3 RXD0
    LPC_PINCON->PINSEL0 &= ~((3 << 4) | (3 << 6));
    LPC_PINCON->PINSEL0 |=  ((1 << 4) | (1 << 6));

    uint32_t pclk = SystemCoreClock / 4;
    uint32_t Fdiv = (pclk / 16) / baudrate;

    LPC_UART0->LCR = 0x83;                     // 8N1, DLAB=1
    LPC_UART0->DLM = (Fdiv >> 8) & 0xFF;
    LPC_UART0->DLL = (Fdiv >> 0) & 0xFF;
    LPC_UART0->LCR = 0x03;                     // 8N1, DLAB=0
}

// === retarget printf ?? UART0 ===
// (????????????? struct __FILE ???)
int fputc(int ch, FILE *f) {
    (void)f;
    while (!(LPC_UART0->LSR & (1 << 5))) { /* wait THRE */ }
    LPC_UART0->THR = (uint8_t)ch;
    return ch;
}

// ?????? MicroLIB/ARMClang: ??? semihosting exits
void _sys_exit(int x) { (void)x; while (1) { __WFI(); } }

// ???????? main ??????? printf
void retarget_printf_init(void) {
    UART0_Init(115200);
}
