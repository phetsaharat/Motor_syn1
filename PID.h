#ifndef PID_H
#define PID_H

typedef struct {
    float Kp;
    float Ki;
    float Kd;

    float prev_error;
    float integral;

    float output_min;
    float output_max;
		float integral_max; 
} PID_Type;

void PID_Init(PID_Type *pid, float Kp, float Ki, float Kd, float out_min, float out_max);
float PID_Compute(PID_Type *pid, float setpoint, float feedback);


#endif
