#ifndef UART_H
#define UART_H

#include <stdint.h>
#include <stdbool.h>

void UART2_Init_100k_8E2(void);

void UART2_SendByte(uint8_t b);
bool UART2_ReadByteNonBlocking(uint8_t* out);
void UART2_SendString(const char* s);	
void UART2_SendHexByte(uint8_t b);
	
#endif

