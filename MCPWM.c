#include "MCPWM.h"
#include <LPC17xx.h>

static MCPWM_CHANNEL_CFG_Type channelsetup[3];

volatile int32_t PWM_PERIOD = 1000; 
int32_t Deadtime = 0;
#define DC_MODE 1

//typedef enum { CW = 0, CCW = 1 } MotorDirection;
MotorDirection motor_direction = CW;

volatile float duty_check;
volatile uint8_t check;

/* HALL */  
const uint8_t hall_seq[] = {4, 5, 1, 3, 2, 6};
#define HALL_SEQ_LEN (sizeof(hall_seq)/sizeof(hall_seq[0]))

volatile uint8_t prev_hall = 0xFF;
volatile uint8_t curr;
int32_t hall_sum = 0;
volatile int32_t hall_dir = 0;

volatile int prev_index;
volatile int curr_index;
volatile int32_t delta;


volatile uint8_t hall_a, hall_b, hall_c;
volatile uint8_t hall_value;
volatile uint8_t commutation_step;


volatile int32_t prev_hall_sum = 0;
volatile int32_t delta;

volatile int count = 0;

volatile uint32_t eint0_counter;
	

const PINSEL_CFG_Type mcpwm_pins[] = {
    {1, 19, 1, 0, 0},  // MCO0A
    {1, 22, 1, 0, 0},  // MCO0B
    {1, 25, 1, 0, 0},  // MCO1A
    {1, 26, 1, 0, 0},  // MCO1B
    {1, 28, 1, 0, 0},  // MCO2A
    {1, 29, 1, 0, 0}   // MCO2B
};

const PINSEL_CFG_Type hallPins[] = {
    {2, 11, 0, 0, 0},  // Hall A  P2.11
    {2, 12, 0, 0, 0},  // Hall B  P2.12
    {2, 13, 0, 0, 0}   // Hall C  P2.13
};

const PINSEL_CFG_Type qeiPins[] = {
    {1, 20, 1, 0, 0}, // PhA
    {1, 23, 1, 0, 0}, // PhB
    {1, 24, 1, 0, 0}  // Index	
};

/* 4 5 1 3 2 6 */  

volatile uint8_t CMT_tbl[2][8] = {
		 /* CW */  {0xF, 1, 5, 0, 3, 2, 4, 0xF},
		 /* CCW  */ {0xF, 4, 2, 3, 0, 5, 1, 0xF}
};

volatile uint32_t QEI_POS_tbl [2][6] = {
    /* CW */
    { 0, 333, 667, 1000, 1333, 1667 },
    /* CCW */
    { 0, 1667, 1333, 1000, 667, 333 }
};


const uint32_t commutation_pattern[6] = {
	
    MCPWM_PATENT_A0 , // Step 0: U+ V- | MCPWM_PATENT_B1
    MCPWM_PATENT_A0 , // Step 1: U+ W- | MCPWM_PATENT_B2
		MCPWM_PATENT_A1 , // Step 2: V+ W- | MCPWM_PATENT_B2
		MCPWM_PATENT_A1 , // Step 3: V+ U- | MCPWM_PATENT_B0
    MCPWM_PATENT_A2 , // Step 4: W+ U- | MCPWM_PATENT_B0
    MCPWM_PATENT_A2   // Step 5: W+ V- | MCPWM_PATENT_B1
    
};

void BLDC_Init(void)
{
    // === Pin Config ===
    PINSEL_ConfigPin((PINSEL_CFG_Type *)&mcpwm_pins[0]);
//    PINSEL_ConfigPin((PINSEL_CFG_Type *)&mcpwm_pins[1]);
    PINSEL_ConfigPin((PINSEL_CFG_Type *)&mcpwm_pins[2]);
//    PINSEL_ConfigPin((PINSEL_CFG_Type *)&mcpwm_pins[3]);
    PINSEL_ConfigPin((PINSEL_CFG_Type *)&mcpwm_pins[4]);
//    PINSEL_ConfigPin((PINSEL_CFG_Type *)&mcpwm_pins[5]);
//		LPC_MCPWM->MCCON_CLR = (1 << 1) | (1 << 3) | (1 << 5);

		LPC_GPIO1->FIODIR |= (1 << 22) | (1 << 26) | (1 << 29);
		LPC_GPIO1->FIOCLR = (1 << 22) | (1 << 26) | (1 << 29);


    // === MCPWM Init ===
    MCPWM_Init(LPC_MCPWM);

    // === Channel 0 ===
    channelsetup[0].channelType = MCPWM_CHANNEL_EDGE_MODE;
    channelsetup[0].channelPolarity = MCPWM_CHANNEL_PASSIVE_LO;
    channelsetup[0].channelDeadtimeEnable = ENABLE;
    channelsetup[0].channelDeadtimeValue = Deadtime;
    channelsetup[0].channelUpdateEnable = ENABLE;
    channelsetup[0].channelTimercounterValue = 0;
    channelsetup[0].channelPeriodValue = PWM_PERIOD;
    channelsetup[0].channelPulsewidthValue = 0;
    MCPWM_ConfigChannel(LPC_MCPWM, 0, &channelsetup[0]);
//    MCPWM_WriteToShadow(LPC_MCPWM, 0, &channelsetup[0]);

    // === Channel 1 ===
    channelsetup[1].channelType = MCPWM_CHANNEL_EDGE_MODE;
    channelsetup[1].channelPolarity = MCPWM_CHANNEL_PASSIVE_LO;
    channelsetup[1].channelDeadtimeEnable = ENABLE;
    channelsetup[1].channelDeadtimeValue = Deadtime;
    channelsetup[1].channelUpdateEnable = ENABLE;
    channelsetup[1].channelTimercounterValue = 0;
    channelsetup[1].channelPeriodValue = PWM_PERIOD;
    channelsetup[1].channelPulsewidthValue = 0;
    MCPWM_ConfigChannel(LPC_MCPWM, 1, &channelsetup[1]);
//    MCPWM_WriteToShadow(LPC_MCPWM, 1, &channelsetup[1]);

    // === Channel 2 ===
    channelsetup[2].channelType = MCPWM_CHANNEL_EDGE_MODE;
    channelsetup[2].channelPolarity = MCPWM_CHANNEL_PASSIVE_LO;
    channelsetup[2].channelDeadtimeEnable = ENABLE;
    channelsetup[2].channelDeadtimeValue = Deadtime;
    channelsetup[2].channelUpdateEnable = ENABLE;
    channelsetup[2].channelTimercounterValue = 0;
    channelsetup[2].channelPeriodValue = PWM_PERIOD;
    channelsetup[2].channelPulsewidthValue = 0;
    MCPWM_ConfigChannel(LPC_MCPWM, 2, &channelsetup[2]);
//    MCPWM_WriteToShadow(LPC_MCPWM, 2, &channelsetup[2]);
}

void BLDC_EN(void){
		#if DC_MODE
			MCPWM_DCMode(LPC_MCPWM, ENABLE, DISABLE, 0);
		#endif
		MCPWM_Start(LPC_MCPWM, 1, 1, 1);  // Start all 3 channels
		MCPWM_SetDuty(0);
}


void MCPWM_SetDuty(float duty_percent) {
    // Invert the duty_percent to map 0-100 to 100-0
		if(duty_percent >=0){
			motor_direction = CW;
		}
		if(duty_percent < 0){
			motor_direction = CCW;
		}
		duty_real = duty_percent;
		
    duty_percent = 100.0f - fabs(duty_percent);
		
		
    if (duty_percent <= 0.0f) duty_percent = 0.0f;
    if (duty_percent >= 100.0f) duty_percent = 100.0f;
		
		duty_check = duty_percent;
	
    uint32_t duty_value = (uint32_t)((duty_percent / 100.0f) * PWM_PERIOD);
    
    channelsetup[0].channelPulsewidthValue = duty_value;
    MCPWM_WriteToShadow(LPC_MCPWM, 0, &channelsetup[0]);
    
    channelsetup[1].channelPulsewidthValue = duty_value;
    MCPWM_WriteToShadow(LPC_MCPWM, 1, &channelsetup[1]);
    
    channelsetup[2].channelPulsewidthValue = duty_value;
    MCPWM_WriteToShadow(LPC_MCPWM, 2, &channelsetup[2]);
}

void EINT_init(void) {
    // Set P2.11 (EINT1), P2.12 (EINT2), P2.13 (EINT3)
    LPC_PINCON->PINSEL4 &= ~((0x3 << 22) | (0x3 << 24) | (0x3 << 26));
    LPC_PINCON->PINSEL4 |=  ((0x1 << 22) | (0x1 << 24) | (0x1 << 26));  // Function = EINTx

    LPC_PINCON->PINMODE4 &= ~((0x3 << 22) | (0x3 << 24) | (0x3 << 26)); // Pull-up

    LPC_SC->EXTMODE  = (1 << 1) | (1 << 2) | (1 << 3);   // Edge sensitive
    LPC_SC->EXTPOLAR = (1 << 1) | (1 << 2) | (1 << 3);   // Start with rising edge

    NVIC_EnableIRQ(EINT1_IRQn);
    NVIC_EnableIRQ(EINT2_IRQn);
    NVIC_EnableIRQ(EINT3_IRQn);
}



void EINT1_IRQHandler(void) {
    HALL_Commutate();

    if ((LPC_GPIO2->FIOPIN >> 11) & 0x1) {
        LPC_SC->EXTPOLAR &= ~(1 << 1);
    } else {
        LPC_SC->EXTPOLAR |= (1 << 1);
    }

    LPC_SC->EXTINT = (1 << 1);
}

void EINT2_IRQHandler(void) {
    HALL_Commutate();

    if ((LPC_GPIO2->FIOPIN >> 12) & 0x1) {
        LPC_SC->EXTPOLAR &= ~(1 << 2);
    } else {
        LPC_SC->EXTPOLAR |= (1 << 2);
    }

    LPC_SC->EXTINT = (1 << 2);
}

void EINT3_IRQHandler(void) {
    HALL_Commutate();

    if ((LPC_GPIO2->FIOPIN >> 13) & 0x1) {
        LPC_SC->EXTPOLAR &= ~(1 << 3);
    } else {
        LPC_SC->EXTPOLAR |= (1 << 3);
    }

    LPC_SC->EXTINT = (1 << 3);
}



//void EINT_init(void)
//{

//    LPC_PINCON->PINSEL4 &= ~((0x03 << 22) | (0x03 << 24) | (0x03 << 26));
//    LPC_PINCON->PINMODE4 &= ~((0x03 << 22) | (0x03 << 24) | (0x03 << 26));
//    LPC_GPIO2->FIODIR &= ~((1 << 11) | (1 << 12) | (1 << 13));
//    LPC_GPIOINT->IO2IntClr = (1 << 11) | (1 << 12) | (1 << 13);

//    LPC_GPIOINT->IO2IntEnR = (1 << 11) | (1 << 12) | (1 << 13);  // Rising edge
//    LPC_GPIOINT->IO2IntEnF = (1 << 11) | (1 << 12) | (1 << 13);  // Falling edge


//    NVIC_EnableIRQ(EINT3_IRQn);
//}



//void EINT3_IRQHandler(void)
//{
//    if (LPC_GPIOINT->IO2IntStatR & (1 << 11) || LPC_GPIOINT->IO2IntStatF & (1 << 11)) {
//			HALL_Commutate();
//    }

//    if (LPC_GPIOINT->IO2IntStatR & (1 << 12) || LPC_GPIOINT->IO2IntStatF & (1 << 12)) {
//			HALL_Commutate();
//    }

//    if (LPC_GPIOINT->IO2IntStatR & (1 << 13) || LPC_GPIOINT->IO2IntStatF & (1 << 13)) {
//			HALL_Commutate();
//    }
//    LPC_GPIOINT->IO2IntClr = (1 << 11) | (1 << 12) | (1 << 13);
//}



void HALL_Read(void) {
    uint32_t val = GPIO_ReadValue(2);
    hall_a = (val >> 11) & 0x01; // P2.11
    hall_b = (val >> 12) & 0x01; // P2.12
    hall_c = (val >> 13) & 0x01; // P2.13
    hall_value = (hall_a << 2) | (hall_b << 1) | hall_c;
		Sum_Hall();
}

void HALL_Commutate(void) {
		HALL_Read();
		if (hall_value < 8 && CMT_tbl[motor_direction][hall_value] != 0xF) {
        commutation_step = CMT_tbl[motor_direction][hall_value];
        BLDC_Commutate(commutation_step);
    }
}

void BLDC_Commutate(uint8_t step)
{
		uint32_t pattern = commutation_pattern[step];
    LPC_MCPWM->MCCCP = pattern;
		switch (step) {
    case 0:
				LPC_GPIO1->FIOCLR = (1 << 22);
				LPC_GPIO1->FIOSET = (1 << 26);
				LPC_GPIO1->FIOCLR = (1 << 29);
				check = 0;
        break;
    case 1:
				LPC_GPIO1->FIOCLR = (1 << 22);
				LPC_GPIO1->FIOCLR = (1 << 26);
				LPC_GPIO1->FIOSET = (1 << 29);
				check = 1;
        break;
    case 2:
				LPC_GPIO1->FIOCLR = (1 << 22);
				LPC_GPIO1->FIOCLR = (1 << 26);
				LPC_GPIO1->FIOSET = (1 << 29);
				check = 2;
        break;
		case 3:
				LPC_GPIO1->FIOSET = (1 << 22);
				LPC_GPIO1->FIOCLR = (1 << 26);
				LPC_GPIO1->FIOCLR = (1 << 29);
				check = 3;
        break;
		case 4:
				LPC_GPIO1->FIOSET = (1 << 22);
				LPC_GPIO1->FIOCLR = (1 << 26);
				LPC_GPIO1->FIOCLR = (1 << 29);
				check = 4;
        break;
		case 5:
				LPC_GPIO1->FIOCLR = (1 << 22);
				LPC_GPIO1->FIOSET = (1 << 26);
				LPC_GPIO1->FIOCLR = (1 << 29);
				check = 5;
        break;
		}
}

void BLDC_Stop(void)
{
		LPC_MCPWM->MCCCP = 0;
		LPC_GPIO2->FIOCLR = (1 << 22) | (1 << 26) | (1 << 29);
		duty = 0;
    MCPWM_SetDuty(0);
}

int32_t Sum_Hall(void) {
    curr = hall_value;

    if (prev_hall == 0xFF) {
        prev_hall = curr;
    }

		prev_index = -1;
		curr_index = -1;


    for (uint8_t i = 0; i < HALL_SEQ_LEN; i++) {
        if (hall_seq[i] == prev_hall) prev_index = i;
        if (hall_seq[i] == curr) curr_index = i;
    }

    if (prev_index != -1 && curr_index != -1) {
        if ((prev_index + 1) % HALL_SEQ_LEN == curr_index) {
            hall_sum += 1;
						hall_dir +=1;
        } else if ((curr_index + 1) % HALL_SEQ_LEN == prev_index) {
            hall_sum -= 1;
						hall_dir -=1;
        }
    }
    prev_hall = curr;
		return hall_sum;
}

// ========== QEI ==========

void QEI_Initialize(void)
{
    QEI_CFG_Type qeiConfig;
    QEI_RELOADCFG_Type reloadConfig;

    for (unsigned int i = 0; i < sizeof(qeiPins) / sizeof(PINSEL_CFG_Type); i++) {
        PINSEL_ConfigPin((PINSEL_CFG_Type *)&qeiPins[i]);
    }

    QEI_ConfigStructInit(&qeiConfig);
    qeiConfig.SignalMode = QEI_SIGNALMODE_QUAD;
    qeiConfig.CaptureMode = QEI_CAPMODE_4X;
//		LPC_QEI->QEICON = (1 << 3);
		
    QEI_Init(LPC_QEI, &qeiConfig);
		
    QEI_SetMaxPosition(LPC_QEI, ENCODER_PPR -1);

    reloadConfig.ReloadOption = QEI_TIMERRELOAD_USVAL;
    reloadConfig.ReloadValue = 1000;  //1ms
    QEI_SetTimerReload(LPC_QEI, &reloadConfig);
//    LPC_QEI->QEICON |= (1 << 0);
		
		QEI_IntCmd(LPC_QEI, QEI_INTFLAG_TIM_Int, ENABLE);
		NVIC_EnableIRQ(QEI_IRQn);
}

uint8_t QEI_GetDirection(LPC_QEI_TypeDef *QEIx) {
    return (QEIx->QEISTAT & QEI_STATUS_DIR) ? 1 : 0;
}
