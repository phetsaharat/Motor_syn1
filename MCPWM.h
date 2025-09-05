#ifndef __MCPWM_H__
#define __MCPWM_H__


#include "lpc17xx_mcpwm.h"
#include "lpc17xx_pinsel.h"
#include "lpc17xx_gpio.h"
#include "lpc17xx_qei.h"
#include <stdint.h>
#include <math.h>


void BLDC_Init(void);
void EINT_init(void);
void MCPWM_SetDuty(float duty_percent);
void BLDC_EN(void);
void BLDC_Commutate(uint8_t step);
void HALL_Read(void);
void HALL_Commutate(void);
void BLDC_Stop(void);
void HALL_Read(void);
int32_t Sum_Hall(void);
void FAULT_Status(void);
void Reset_FAULT_Status(void);
void QEI_Initialize(void);
uint8_t QEI_GetDirection(LPC_QEI_TypeDef *QEIx);

extern volatile uint16_t ENCODER_PPR; 
extern volatile float duty;
extern volatile float duty_real;

typedef enum {
    CW = 0,
    CCW = 1
} MotorDirection;

extern MotorDirection motor_direction;

typedef struct {
    float raw_rpm;        // [RPM] before filtering
    float rpm_filtered;   // [RPM] after filtering
    float raw_rads;       // [rad/s] before filtering
    float rads_filtered;  // [rad/s] after filtering
    float raw_degs;       // [degree/s] before filtering
    float degs_filtered;  // [degree/s] after filtering
} RPM_Result;


RPM_Result BLDC_GetRPM_LPF(void);
uint32_t ReadMotorRPM(void);

#endif
