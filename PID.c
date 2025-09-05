#include "PID.h"
#include <math.h>

volatile float error = 0;
volatile float output = 0;

float MAX_INT = 30000;

void PID_Init(PID_Type *pid, float Kp, float Ki, float Kd, float out_min, float out_max) {
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
//    pid->prev_error = 0.0f;
//    pid->integral = 0.0f;
    pid->output_min = out_min;
    pid->output_max = out_max;
		pid->integral_max = MAX_INT;

}

float PID_Compute(PID_Type *pid, float setpoint, float feedback) {
    float error = setpoint - feedback;
    float dt = 0.001f;

    pid->integral += error * dt;

    if (pid->integral > pid->integral_max) pid->integral = pid->integral_max;
    if (pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;

    float derivative = (error - pid->prev_error) / dt;
	
    float output = pid->Kp * error + pid->Ki * pid->integral + pid->Kd * derivative;

    if (output > pid->output_max) output = pid->output_max;
    if (output < pid->output_min) output = pid->output_min;

    pid->prev_error = error;
//		if (setpoint == 0 && fabs(feedback) < 0.1f){
//			output = 0;
//			pid->integral = 0;
//		}
    return output;
}

