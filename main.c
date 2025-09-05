#include <LPC17xx.h>
#include "MCPWM.h"
#include "PID.h"
#include "can.h"
#include "Trajectory.h"
#include <stdio.h>
#include <string.h>
#include <math.h> 
#include "uart.h"
#include "sbus.h"

// ========== System Defines & Constants ==========
#define PI              3.14159265358979323846f
#define use_hall        0
#define RPM_LPF_ALPHA   0.2f
#define pos_limit_high  850
#define pos_limit_low  -850
#define vel_limit_high  1000
#define vel_limit_low  -1000

// ========== Global Timebase Counters ==========
volatile uint32_t tick_ms = 0;
volatile uint32_t now;
volatile uint32_t cnt_1s=0, cnt_1ms=0, cnt_10ms=0, cnt_20ms=0, cnt_5s=0;

// ========== Mode / State Machine ==========
uint8_t  Mode       = 0;
uint8_t  qei_dir    = 0;
uint8_t  fault_flags = 0;

// ========== Control Variables ==========
volatile float duty        = 0;
volatile float duty_offset = 0;
volatile float duty_real   = 0;

float setpoint_up = 0;

// ========== Feedback Variables ==========
// Encoder / Hall
extern volatile int32_t hall_sum;
extern volatile int32_t PWM_PERIOD;
extern volatile uint8_t hall_value;
extern volatile uint8_t commutation_step;
volatile int32_t encoder_position = 0;
volatile int32_t encoder_index    = 0;
volatile uint32_t vel_cap         = 0;
uint32_t position_old    = 0;
SBUS_Packet pkt;

// Position / Velocity / Accelaration feedback
float   position_deg        = 0;
float   position_rad        = 0;
float   velocity_rpm        = 0;
float   velocity_rpm_LPF    = 0;
float   velocity_rads       = 0;
float   velocity_deg        = 0;
float   rpm_raw             = 0;
float   rpm_filtered        = 0;
static float prev_velocity_deg = 0;
static float prev_velocity_rpm = 0;
static float acceleration_deg = 0;
static float acceleration_rpm = 0;
static float acceleration_deg_LPF = 0;
static float acceleration_rpm_LPF = 0;
static uint32_t prev_time = 0;
// Fault flags
volatile uint8_t encoder_fault  			= 0;
volatile uint8_t sensor_fault					= 0;
volatile uint8_t over_current_fault   = 0;
volatile uint8_t can_fault 				 		= 0;
volatile uint8_t uvw_error_fault   		= 0;
volatile uint8_t system_hard_fault 		= 0;

// ========== PID Control ==========

float Kp_pos = 8.25f; //0.05
float Ki_pos = 1.5e-06f; //0.02
float Kd_pos = 2.5e-05f; //0.01

float Kp_velo = 0.0135f; //0.01025f // OLD motor
float Ki_velo = 2.8885f; //0.02085f
float Kd_velo = 5.5e-06f; //0.00006f

PID_Type pid_pos;
PID_Type pid_vel;

int32_t position_setpoint;
float prev_position_setpoint;
float vel_setpoint;

int32_t setpoint_value;


// ========== Trajectory ==========
Trajectory_t traj;

// ========== CAN Buffers ==========
CAN_MSG MsgBuf_TX1, MsgBuf_TX2; /* TX and RX Buffers for CAN message */
CAN_MSG MsgBuf_RX1, MsgBuf_RX2; /* TX and RX Buffers for CAN message */
volatile uint32_t CAN1RxDone = FALSE, CAN2RxDone = FALSE;

unsigned char *ptrRxA;
unsigned char *ptrRxB;
unsigned char *ptrTxA;
unsigned char *ptrTxB;

// ========== Debug / Test ==========
int32_t check56;
uint32_t sbus_count1;
uint32_t sbus_count2;

// ========== Mechanical Config ==========
volatile float GEAR_RATIO = 20.0;
volatile uint16_t ENCODER_PPR = 10000;
				
// ========== Activate ==========
uint8_t gui_connect;
static uint8_t sent_on_connect = 0;

uint8_t activate_config;
uint8_t activate_steer;
uint8_t rst_qei;
uint8_t remote_mode;


static inline float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : (x > hi ? hi : x);
}

void Call_1ms(void) {
	
	if(Mode == 5){
		Trajectory_Update(&traj, 0.001f);
	}
}

void Call_10ms(void) {
		static int stuck_counter = 0;
    qei_dir = QEI_GetDirection(LPC_QEI);
    if ((motor_direction != qei_dir)&&
				((duty > 6.0f && velocity_deg < -15.0f) ||
        (duty < -6.0f && velocity_deg > 15.0f))) {
				stuck_counter++;
				if (stuck_counter > 10) {
            uvw_error_fault = 1;
						check56 = 4;
				}
    }
		if ((fabsf(duty) > 15.0f) &&
				((motor_direction == CW  && velocity_deg < 20.0f) ||
				 (motor_direction == CCW && velocity_deg > -20.0f))) {
				stuck_counter++;
				if (stuck_counter > 100) {
						uvw_error_fault = 1;
						check56 = 2;
				}
		} else {
				stuck_counter = 0;
		}
	
}



// -------- Pending list 20ms --------
#define MAX_TX_PER_CYCLE  12

static CAN_MSG   g_tx_list[MAX_TX_PER_CYCLE];
static uint8_t   g_tx_count = 0;
static uint8_t   g_tx_index = 0;

static void CAN_TxPump(void)
{
    while (g_tx_index < g_tx_count) {
        if (CAN1_SendMessage(&g_tx_list[g_tx_index])) {
            g_tx_index++;
        } else {
            break;
        }
    }

    if (g_tx_index >= g_tx_count) {
        g_tx_index = 0;
        g_tx_count = 0;
    }
}


void Call_20ms(void) {
    CAN_MSG msg;
    unsigned char* ptrTxA = (unsigned char*)&msg.DataA;
    unsigned char* ptrTxB = (unsigned char*)&msg.DataB;
    uint32_t temp;

    g_tx_index = 0;
    g_tx_count = 0;

    msg.Frame = 0x00080000; // DLC=8
		if (gui_connect && !sent_on_connect) {
        // ---- 0x510 #1: Kp_pos, Kp_velo ----
        msg.MsgID = 0x510;
        memcpy(&temp, &Kp_pos,  sizeof(float));
        ptrTxA[0]=(temp>>24)&0xFF; ptrTxA[1]=(temp>>16)&0xFF; ptrTxA[2]=(temp>>8)&0xFF; ptrTxA[3]=temp&0xFF;
        memcpy(&temp, &Kp_velo, sizeof(float));
        ptrTxB[0]=(temp>>24)&0xFF; ptrTxB[1]=(temp>>16)&0xFF; ptrTxB[2]=(temp>>8)&0xFF; ptrTxB[3]=temp&0xFF;
        g_tx_list[g_tx_count++] = msg;

        // ---- 0x511 #2: Ki_pos, Ki_velo ----
        msg.MsgID = 0x511;
        memcpy(&temp, &Ki_pos,  sizeof(float));
        ptrTxA[0]=(temp>>24)&0xFF; ptrTxA[1]=(temp>>16)&0xFF; ptrTxA[2]=(temp>>8)&0xFF; ptrTxA[3]=temp&0xFF;
        memcpy(&temp, &Ki_velo, sizeof(float));
        ptrTxB[0]=(temp>>24)&0xFF; ptrTxB[1]=(temp>>16)&0xFF; ptrTxB[2]=(temp>>8)&0xFF; ptrTxB[3]=temp&0xFF;
        g_tx_list[g_tx_count++] = msg;

        // ---- 0x512 #3: Kd_pos, Kd_velo ----
        msg.MsgID = 0x512;
        memcpy(&temp, &Kd_pos,  sizeof(float));
        ptrTxA[0]=(temp>>24)&0xFF; ptrTxA[1]=(temp>>16)&0xFF; ptrTxA[2]=(temp>>8)&0xFF; ptrTxA[3]=temp&0xFF;
        memcpy(&temp, &Kd_velo, sizeof(float));
        ptrTxB[0]=(temp>>24)&0xFF; ptrTxB[1]=(temp>>16)&0xFF; ptrTxB[2]=(temp>>8)&0xFF; ptrTxB[3]=temp&0xFF;
        g_tx_list[g_tx_count++] = msg;

        // ---- 0x513 #4: GEAR_RATIO (float), ENCODER_PPR (u16 BE), PWM_PERIOD (u16 BE) ----
        msg.MsgID = 0x513;
        memcpy(&temp, &GEAR_RATIO, sizeof(float));
        ptrTxA[0]=(temp>>24)&0xFF; ptrTxA[1]=(temp>>16)&0xFF; ptrTxA[2]=(temp>>8)&0xFF; ptrTxA[3]=temp&0xFF;
        ptrTxB[0] = (unsigned char)((ENCODER_PPR >> 8) & 0xFF);
        ptrTxB[1] = (unsigned char)( ENCODER_PPR       & 0xFF);
        ptrTxB[2] = (unsigned char)((PWM_PERIOD  >> 8) & 0xFF);
        ptrTxB[3] = (unsigned char)( PWM_PERIOD        & 0xFF);
        g_tx_list[g_tx_count++] = msg;

        sent_on_connect = 1;
    }
    // ---- ID 0x123 ----
    msg.MsgID = 0x123;
    memcpy(&temp, &position_setpoint, sizeof(int32_t));
    ptrTxA[0] = (unsigned char)((temp >> 24) & 0xFF);
    ptrTxA[1] = (unsigned char)((temp >> 16) & 0xFF);
    ptrTxA[2] = (unsigned char)((temp >> 8)  & 0xFF);
    ptrTxA[3] = (unsigned char)( temp        & 0xFF);
    ptrTxB[0] = 0; ptrTxB[1] = 0; ptrTxB[2] = 0; ptrTxB[3] = 0;
    g_tx_list[g_tx_count++] = msg;

    // ---- ID 0x302 ----
    msg.MsgID = 0x302;
    memcpy(&temp, &duty, sizeof(float));
    ptrTxA[0] = (unsigned char)((temp >> 24) & 0xFF);
    ptrTxA[1] = (unsigned char)((temp >> 16) & 0xFF);
    ptrTxA[2] = (unsigned char)((temp >> 8)  & 0xFF);
    ptrTxA[3] = (unsigned char)( temp        & 0xFF);
    ptrTxB[0] = fault_flags;
    ptrTxB[1] = hall_value;
    ptrTxB[2] = commutation_step;
    ptrTxB[3] = 0x00;
    g_tx_list[g_tx_count++] = msg;

    // ---- ID 0x402 ----
    msg.MsgID = 0x402;
    memcpy(&temp, &position_setpoint, sizeof(float));
    ptrTxA[0] = (unsigned char)((temp >> 24) & 0xFF);
    ptrTxA[1] = (unsigned char)((temp >> 16) & 0xFF);
    ptrTxA[2] = (unsigned char)((temp >> 8)  & 0xFF);
    ptrTxA[3] = (unsigned char)( temp        & 0xFF);
    memcpy(&temp, &position_deg, sizeof(float));
    ptrTxB[0] = (unsigned char)((temp >> 24) & 0xFF);
    ptrTxB[1] = (unsigned char)((temp >> 16) & 0xFF);
    ptrTxB[2] = (unsigned char)((temp >> 8)  & 0xFF);
    ptrTxB[3] = (unsigned char)( temp        & 0xFF);
    g_tx_list[g_tx_count++] = msg;

    // ---- ID 0x125 ----
    msg.MsgID = 0x125;
    ptrTxA[0] = 0x00; ptrTxA[1] = 0x00; ptrTxA[2] = 0x00; ptrTxA[3] = 0x00;
    memcpy(&temp, &velocity_deg, sizeof(float));
    ptrTxB[0] = (unsigned char)((temp >> 24) & 0xFF);
    ptrTxB[1] = (unsigned char)((temp >> 16) & 0xFF);
    ptrTxB[2] = (unsigned char)((temp >> 8)  & 0xFF);
    ptrTxB[3] = (unsigned char)( temp        & 0xFF);
    g_tx_list[g_tx_count++] = msg;

    // ---- ID 0x126 ----
    msg.MsgID = 0x126;
    ptrTxA[0] = 0x00; ptrTxA[1] = 0x00; ptrTxA[2] = 0x00; ptrTxA[3] = 0x00;
    memcpy(&temp, &velocity_deg, sizeof(float));
    ptrTxB[0] = (unsigned char)((temp >> 24) & 0xFF);
    ptrTxB[1] = (unsigned char)((temp >> 16) & 0xFF);
    ptrTxB[2] = (unsigned char)((temp >> 8)  & 0xFF);
    ptrTxB[3] = (unsigned char)( temp        & 0xFF);
    g_tx_list[g_tx_count++] = msg;

    // ---- ID 0x127 ----
    msg.MsgID = 0x127;
    ptrTxA[0] = 0x00; ptrTxA[1] = 0x00; ptrTxA[2] = 0x00; ptrTxA[3] = 0x00;
    memcpy(&temp, &velocity_deg, sizeof(float));
    ptrTxB[0] = (unsigned char)((temp >> 24) & 0xFF);
    ptrTxB[1] = (unsigned char)((temp >> 16) & 0xFF);
    ptrTxB[2] = (unsigned char)((temp >> 8)  & 0xFF);
    ptrTxB[3] = (unsigned char)( temp        & 0xFF);
    g_tx_list[g_tx_count++] = msg;
}


void Call_1s(void) {
}

void SysTick_Handler(void) {
    tick_ms++;
		Call_1ms();
}

void NVIC_Priority(void) {
    NVIC_SetPriority(EINT1_IRQn, 1);
    NVIC_SetPriority(EINT2_IRQn, 1);
    NVIC_SetPriority(EINT3_IRQn, 1);
    NVIC_SetPriority(QEI_IRQn,   2);
		NVIC_SetPriority(SysTick_IRQn, 2);
		NVIC_SetPriority(CAN_IRQn, 3);
		NVIC_SetPriority(UART2_IRQn, 3);
}

// Big edian
uint32_t load_u32be(const unsigned char *buf) {
    return (uint32_t)buf[0] << 24 | (uint32_t)buf[1] << 16 |
           (uint32_t)buf[2] <<  8 | (uint32_t)buf[3];
}

float load_floatbe(const unsigned char *buf) {
    uint32_t i = load_u32be(buf);
    float f;
    memcpy(&f, &i, 4);
    return f;
}

int32_t load_i32(const unsigned char *buf, int index) {
    return ((int32_t)buf[index + 3] << 24) |
           ((int32_t)buf[index + 2] << 16) |
           ((int32_t)buf[index + 1] << 8)  |
           ((int32_t)buf[index + 0]);
}

int16_t load_i16(const unsigned char *buf, int index) {
    return (int16_t)buf[index+1] << 8 | (int16_t)buf[index];
}

int8_t load_i8(const unsigned char *buf, int index) {
    return (int8_t)buf[index];
}

void HardFault_Handler(void) {
    system_hard_fault = 1;
}

void test_hardfault(void) {
    volatile int *invalid_address = (int *)0xFFFFFFF0;
    *invalid_address = 123; //  Hard Fault
}

void update_fault_flags(void) {
			if (encoder_fault)         			fault_flags |= (1 << 0);
			if (sensor_fault)        				fault_flags |= (1 << 1);
			if (over_current_fault)         fault_flags |= (1 << 2);
			if (can_fault)              		fault_flags |= (1 << 3);
			if (uvw_error_fault)            fault_flags |= (1 << 4);
			if (system_hard_fault) 					fault_flags |= (1 << 5);
}

void CAN1_ProcessMessage(void)
{
    if (CAN1RxDone == TRUE) {
        CAN1RxDone = FALSE;

        switch (MsgBuf_RX1.MsgID) {
            case 0x202: {
                unsigned char *A = (unsigned char*)&MsgBuf_RX1.DataA;
								unsigned char *B = (unsigned char*)&MsgBuf_RX1.DataB;
								activate_steer = (load_i8(A, 0) >> 0) & 0x01;
								rst_qei = (load_i8(A, 0) >> 1) & 0x01;
								gui_connect = (load_i8(A, 0) >> 2) & 0x01;
							
							  static uint8_t prev_gui = 0;
							
								if (gui_connect && !prev_gui) {
										sent_on_connect = 0;
								}
								prev_gui = gui_connect;
								Mode = (uint8_t)load_i8(B, 0);
								if (load_i8(B, 1) == 1) {
                    NVIC_SystemReset();
                }
								if(activate_steer == 1){
									setpoint_value = load_i16(A, 1);
									if(Mode == 1){
										position_setpoint = setpoint_value;
										if (position_setpoint > 850) position_setpoint = 850;
										else if (position_setpoint < -850) position_setpoint = -850;
									}
									if(Mode == 2){
										vel_setpoint = setpoint_value;
										if (vel_setpoint > 1000) vel_setpoint = 1000;
										else if (vel_setpoint < -1000) vel_setpoint = -1000;
									}
									if(Mode == 3){
										duty = (float)setpoint_value;
										if (duty > 100) duty = 100;
										else if (duty < -100) duty = -100;
									}
									if(rst_qei == 1){
										    LPC_QEI->QEICON |= (1u << 0) | (1u << 1) | (1u << 2);  // RESP | RESPI | RESV
												encoder_index = 0;
												position_old  = QEI_GetPosition(LPC_QEI); 
									}
								}
                break;
            }

            case 0x204: {
                // layout:
                // A[0]=activate_config, A[2]=control, A[3]=k_sel
                // B[0..3] = float parameter
                unsigned char *A = (unsigned char*)&MsgBuf_RX1.DataA;
                unsigned char *B = (unsigned char*)&MsgBuf_RX1.DataB;
							
								activate_config = (uint8_t)load_i8(A, 0); 
                uint8_t ctrl  = (uint8_t)load_i8(A, 2);  // 0x01 pos, 0x02 vel
                uint8_t k_sel = (uint8_t)load_i8(A, 3);  // 0x01 Kp, 0x02 Ki, 0x03 Kd
                float k_val = load_floatbe(B);
							
								if(activate_config == 1){
										if (ctrl == 0x01) {                 // Position loop
												if      (k_sel == 0x01) Kp_pos = k_val;
												else if (k_sel == 0x02) Ki_pos = k_val;
												else if (k_sel == 0x03) Kd_pos = k_val;
												PID_Init(&pid_pos, Kp_pos, Ki_pos, Kd_pos, -350.0f, 350.0f);
										}
										else if (ctrl == 0x02) {            // Velocity loop
												if      (k_sel == 0x01) Kp_velo = k_val;
												else if (k_sel == 0x02) Ki_velo = k_val;
												else if (k_sel == 0x03) Kd_velo = k_val;
												PID_Init(&pid_vel, Kp_velo, Ki_velo, Kd_velo, -100.0f, 100.0f);
										}
								}

                break;
            }

            case 0x205:{
                unsigned char *A = (unsigned char*)&MsgBuf_RX1.DataA;
                unsigned char *B = (unsigned char*)&MsgBuf_RX1.DataB;
								if(activate_config == 1 && duty == 0){
									ENCODER_PPR  = load_i16(A, 0);
									PWM_PERIOD = load_i16(A, 2);
									GEAR_RATIO = load_floatbe(B);
									QEI_Initialize();
									BLDC_Init();
								}
                break;
            }

            default:

                break;
        }
    }
}

void HandleSBUSControl(void) {
    if (SBUS_RO_PollAndRead(&pkt)) {
        int32_t x = pkt.ch[1];

        if (pkt.failsafe) {
            sbus_count1++;
        }
				if (pkt.frame_lost) {
            sbus_count2++;
        }
				else {
            if (x < 0x130)  x = 0x130;
            if (x > 0x6D0) x = 0x6D0;
            
            if (pkt.ch[3] == 0x6D0) {
                remote_mode = 0;
                position_setpoint = ((x - 304) * (pos_limit_high - pos_limit_low)) 
                                  / (1744 - 304) + pos_limit_low;
            }
            else if (pkt.ch[3] == 0x130) {
                remote_mode = 1;
                vel_setpoint = ((x - 304) * (vel_limit_high - vel_limit_low)) 
                             / (1744 - 304) + vel_limit_low;
            }
        }
    }
}


int main(void) {
		SystemInit();
		SysTick_Config(SystemCoreClock / 1000);
		BLDC_Init();
		BLDC_EN();
		QEI_Initialize();
		CAN_Init(BITRATE500K30MHZ);
		CAN_SetACCF(ACCF_BYPASS);
		EINT_init();
		NVIC_Priority();
		PID_Init(&pid_pos, Kp_pos , Ki_pos, Kd_pos, -1000.0f, 1000.0f);  // output: vel_setpoint
		PID_Init(&pid_vel, Kp_velo, Ki_velo, Kd_velo, -100.0f, 100.0f);    // output: duty
		UART2_Init_100k_8E2();
		SBUS_RO_Init(); 

		fault_flags = 0;
		now = tick_ms;
    cnt_10ms = now + 10;
    cnt_20ms = now + 20;
    cnt_1s   = now + 1000;
		
		
    while (1) {
			PID_Init(&pid_pos, Kp_pos , Ki_pos, Kd_pos, -500.0f, 500.0f);  // output: vel_setpoint
			PID_Init(&pid_vel, Kp_velo, Ki_velo, Kd_velo, -100.0f, 100.0f);    // output: duty		
			now = tick_ms;
      while ((int32_t)(now - cnt_10ms) >= 0) { cnt_10ms += 10;   Call_10ms(); }
      while ((int32_t)(now - cnt_20ms) >= 0) { cnt_20ms += 20;   Call_20ms(); }
      while ((int32_t)(now - cnt_1s)   >= 0) { cnt_1s   += 1000; Call_1s();   }
			update_fault_flags(); 
			CAN_TxPump(); 
			CAN1_ProcessMessage();
			if (Mode == 4) {
					HandleSBUSControl();
			}
			if(position_setpoint != prev_position_setpoint){
					Trajectory_Init(&traj, position_deg, position_setpoint, 500.0f, 5000.0f);
					prev_position_setpoint = position_setpoint;
			}
    }
}

void calculate_acceleration(void) {
    uint32_t current_time = tick_ms;
    uint32_t delta_time = current_time - prev_time;

    if (delta_time >= 50) {
        float delta_velocity_deg = velocity_deg - prev_velocity_deg;
        float delta_velocity_rpm = velocity_rpm - prev_velocity_rpm;
        acceleration_deg = delta_velocity_deg / (delta_time / 1000.0f);
        acceleration_rpm = delta_velocity_rpm / (delta_time / 1000.0f);
			
        acceleration_deg_LPF = RPM_LPF_ALPHA * acceleration_deg + (1.0f - RPM_LPF_ALPHA) * acceleration_deg_LPF;
        acceleration_rpm_LPF = RPM_LPF_ALPHA * acceleration_rpm + (1.0f - RPM_LPF_ALPHA) * acceleration_rpm_LPF;
			
        prev_velocity_deg = velocity_deg;
        prev_velocity_rpm = velocity_rpm;
        prev_time = current_time;
    }
}



void QEI_IRQHandler(void)
{
    if (QEI_GetIntStatus(LPC_QEI, QEI_INTFLAG_TIM_Int) == SET)
    {
        uint32_t pos_now = QEI_GetPosition(LPC_QEI);

        if (pos_now < position_old && (position_old - pos_now) > ENCODER_PPR/2) {
            encoder_index++; 
        }
        else if (pos_now > position_old && (pos_now - position_old) > ENCODER_PPR/2) {
            encoder_index--; 
        }

        position_old = pos_now;
        encoder_position = encoder_index * 10000 + pos_now;
				position_deg = ((float)encoder_position * 360.0f) / (ENCODER_PPR * GEAR_RATIO);
				
				if(Mode == 1 || (Mode == 4 && remote_mode == 0)){
					vel_setpoint = PID_Compute(&pid_pos, position_setpoint, position_deg);
				}
				if(Mode == 5){
					vel_setpoint = PID_Compute(&pid_pos, traj.current_pos, position_deg);
				}
				
        vel_cap = QEI_GetVelocityCap(LPC_QEI);
        velocity_rpm = QEI_CalculateRPM(LPC_QEI, vel_cap, 2500);
        if (LPC_QEI->QEISTAT == 1) {
            velocity_rpm = -velocity_rpm;
        }
				velocity_rpm /= GEAR_RATIO;
        velocity_rpm_LPF = RPM_LPF_ALPHA * velocity_rpm + (1.0f - RPM_LPF_ALPHA) * velocity_rpm_LPF;
        velocity_deg = velocity_rpm_LPF * 6.0f;
				
				calculate_acceleration();
				if((Mode == 1 || Mode == 2 || (Mode == 4 && remote_mode == 0)|| (Mode == 4 && remote_mode == 1)) && activate_steer == 1){
					duty = PID_Compute(&pid_vel, (vel_setpoint), velocity_deg);
				}
				if(Mode == 5){
					duty = PID_Compute(&pid_vel, (traj.current_vel), velocity_deg);
				}
				
				if(fault_flags == 0){
					MCPWM_SetDuty(duty);
				}				
				else if(fault_flags != 0){
					BLDC_Stop();
				}			
        QEI_IntClear(LPC_QEI, QEI_INTFLAG_TIM_Int);
    }
}

