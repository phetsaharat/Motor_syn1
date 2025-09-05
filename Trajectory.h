#ifndef TRAJECTORY_H
#define TRAJECTORY_H

#include <stdint.h>

typedef struct {
    float start_pos;
    float target_pos;
    float current_pos;
    float current_vel;
    float current_acc;

    float Vmax;
    float acc;

    float t_acc;         
    float t_const;       
    float t_total;      
    float time_elapsed;  
    float dir;           

    uint8_t finished;
} Trajectory_t;

void Trajectory_Init(Trajectory_t* traj, float start, float target, float vmax, float acc);
void Trajectory_Update(Trajectory_t* traj, float dt);

#endif
