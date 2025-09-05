#include "LPC17xx.h"
#include <stdint.h>
#include <stdbool.h>

static void UART2_PinInit(void) {
    // TXD2 = P0.10, RXD2 = P0.11
    LPC_PINCON->PINSEL0 &= ~((3U << 20) | (3U << 22));
    LPC_PINCON->PINSEL0 |=  ((1U << 20) | (1U << 22));
}

void UART2_Init_100k_8E2(void) {
    LPC_SC->PCONP |= (1U << 24);

    // PCLK_UART2 = CCLK/4 (??? CCLK=120 MHz => PCLK=30 MHz)
    LPC_SC->PCLKSEL1 &= ~(3U << 16);      // [17:16] = 00

    UART2_PinInit();

    // 8 data, 2 stop, parity enable (Even), DLAB=1 
    LPC_UART2->LCR = (3U<<0) | (1U<<2) | (1U<<3) | (1U<<4) | (1U<<7);

    // 100000
    // Deff = PCLK/(16*baud) = 30e6/(1.6e6) = 18.75
    // DL=15 FDR: MUL=4, DIVADD=1 => 15*(1+1/4) = 18.75
    LPC_UART2->DLM = 0U;
    LPC_UART2->DLL = 15U;
    LPC_UART2->FDR = (4U << 4) | 1U; 

    LPC_UART2->LCR &= ~(1U << 7);
    LPC_UART2->FCR = (1U<<0) | (1U<<1) | (1U<<2);
//    LPC_UART2->IER = 0;
	
		LPC_UART2->IER = (1u << 0); // RBR interrupt enable
    NVIC_EnableIRQ(UART2_IRQn);
}

void UART2_SendByte(uint8_t b) {
    while ((LPC_UART2->LSR & (1U<<5)) == 0) {}
    LPC_UART2->THR = b;
}

bool UART2_ReadByteNonBlocking(uint8_t* out) {
    if (LPC_UART2->LSR & (1U<<0)) {
        *out = (uint8_t)LPC_UART2->RBR;
        return true;
    }
    return false;
}

void UART2_SendString(const char* s){
    while (*s) UART2_SendByte((uint8_t)*s++);
}

void UART2_SendHexByte(uint8_t b){
    const char hex[] = "0123456789ABCDEF";
    uint8_t h1 = hex[(b >> 4) & 0xF];
    uint8_t h2 = hex[b & 0xF];
    UART2_SendByte(h1);
    UART2_SendByte(h2);
    UART2_SendByte(' ');
}