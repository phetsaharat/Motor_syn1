#ifndef SBUS_H
#define SBUS_H

#include <stdint.h>
#include <stdbool.h>

#define SBUS_FRAME_LEN   25u
#define SBUS_START_BYTE  0x0F

typedef struct {
    uint16_t ch[16];
    bool     ch17;
    bool     ch18;
    bool     frame_lost;
    bool     failsafe;
} SBUS_Packet;

void SBUS_RO_Init(void);
bool SBUS_RO_PollAndRead(SBUS_Packet* out);
void SBUS_PrintBuffer(uint8_t* buf);

#endif /* SBUS_H */
