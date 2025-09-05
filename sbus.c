#include "sbus.h"
#include "LPC17xx.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

extern bool UART2_ReadByteNonBlocking(uint8_t* out);
extern void UART2_SendString(const char* s);
extern void UART2_SendHexByte(uint8_t b);

static uint8_t  sbus_buf[SBUS_FRAME_LEN];
static uint8_t  sbus_idx = 0;
static volatile bool    sbus_ready = false;
static volatile uint32_t sbus_rx_bytes = 0;   

static void sbus_parse(const uint8_t *b, SBUS_Packet *o)
{
    o->ch[0]  = ( b[1]       | (b[2]  << 8)) & 0x07FF;
    o->ch[1]  = ((b[2] >> 3) | (b[3]  << 5)) & 0x07FF;
    o->ch[2]  = ((b[3] >> 6) | (b[4]  << 2) | (b[5]  << 10)) & 0x07FF;
    o->ch[3]  = ((b[5] >> 1) | (b[6]  << 7)) & 0x07FF;
    o->ch[4]  = ((b[6] >> 4) | (b[7]  << 4)) & 0x07FF;
    o->ch[5]  = ((b[7] >> 7) | (b[8]  << 1) | (b[9]  << 9)) & 0x07FF;
    o->ch[6]  = ((b[9] >> 2) | (b[10] << 6)) & 0x07FF;
    o->ch[7]  = ((b[10]>> 5) | (b[11] << 3)) & 0x07FF;

    o->ch[8]  = ( b[12]      | (b[13] << 8)) & 0x07FF;
    o->ch[9]  = ((b[13]>> 3) | (b[14] << 5)) & 0x07FF;
    o->ch[10] = ((b[14]>> 6) | (b[15] << 2) | (b[16] << 10)) & 0x07FF;
    o->ch[11] = ((b[16]>> 1) | (b[17] << 7)) & 0x07FF;
    o->ch[12] = ((b[17]>> 4) | (b[18] << 4)) & 0x07FF;
    o->ch[13] = ((b[18]>> 7) | (b[19] << 1) | (b[20] << 9)) & 0x07FF;
    o->ch[14] = ((b[20]>> 2) | (b[21] << 6)) & 0x07FF;
    o->ch[15] = ((b[21]>> 5) | (b[22] << 3)) & 0x07FF;

    uint8_t f   = b[23];
    o->ch17       = (f & 0x01) != 0;
    o->ch18       = (f & 0x02) != 0;
    o->frame_lost = (f & 0x04) != 0;
    o->failsafe   = (f & 0x08) != 0;
}

void SBUS_RO_Init(void)
{
    sbus_idx = 0;
    //FIFO
    LPC_UART2->FCR = (1u<<0) | (1u<<1) | (1u<<2);
}

void SBUS_PrintBuffer(uint8_t* buf) {
    for (int i = 0; i < SBUS_FRAME_LEN; i++) {
        UART2_SendHexByte(buf[i]);
    }
    UART2_SendString("\r\n");
}

//bool SBUS_RO_PollAndRead(SBUS_Packet* out)
//{
//    uint8_t data;
//    bool got = false;

//    while (UART2_ReadByteNonBlocking(&data)) {
//        if (sbus_idx == 0) {
//            if (data == SBUS_START_BYTE) {
//                sbus_buf[sbus_idx++] = data;
//            }
//        } else {
//            sbus_buf[sbus_idx++] = data;

//            if (sbus_idx == SBUS_FRAME_LEN) {
//                if (sbus_buf[24] == 0x00 || sbus_buf[24] == 0x04) {
//										SBUS_PrintBuffer(sbus_buf);
//                    sbus_parse(sbus_buf, out);
//                    got = true;
//                }
//                sbus_idx = 0;
//                break;
//            }
//        }
//    }
//    return got;
//}

void UART2_IRQHandler(void)
{
    while (LPC_UART2->LSR & 1u) {
        uint8_t data = LPC_UART2->RBR;
			
        if (sbus_idx == 0) {
            if (data == SBUS_START_BYTE) {
                sbus_buf[sbus_idx++] = data;
            }
        } else {
            sbus_buf[sbus_idx++] = data;

            if (sbus_idx == SBUS_FRAME_LEN) {
                if (sbus_buf[24] == 0x04) {
                    sbus_ready = true;
                }
                sbus_idx = 0; 
            }
        }
    }
    (void)LPC_UART2->LSR;                      
}

bool SBUS_RO_PollAndRead(SBUS_Packet* out)
{
    if (!sbus_ready) return false;
		
    uint8_t frame[SBUS_FRAME_LEN];
    __disable_irq();
    memcpy(frame, (const void*)sbus_buf, SBUS_FRAME_LEN);
    sbus_ready = false;
    __enable_irq();

    SBUS_PrintBuffer(frame);
    sbus_parse(frame, out);
    return true;
}