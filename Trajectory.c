#include "Trajectory.h"
#include <math.h>

void Trajectory_Init(Trajectory_t* traj, float start, float target, float vmax, float acc) {
    traj->start_pos = start;
    traj->target_pos = target;
    traj->current_pos = start;
    traj->current_vel = 0.0f;
    traj->current_acc = 0.0f;
    traj->Vmax = vmax;
    traj->acc = acc;
    traj->finished = 0;
    traj->time_elapsed = 0.0f;

    traj->dir = (target > start) ? 1.0f : -1.0f;

    float d_total = fabs(target - start);

    traj->t_acc = vmax / acc;
    float d_acc = 0.5f * acc * traj->t_acc * traj->t_acc;

    if (2*d_acc > d_total) {
        traj->t_acc = sqrtf(d_total / acc);
        traj->Vmax = acc * traj->t_acc;
        traj->t_const = 0.0f;
    } else {
        traj->t_const = (d_total - 2*d_acc)/vmax;
    }

    traj->t_total = 2*traj->t_acc + traj->t_const;
}



void Trajectory_Update(Trajectory_t* traj, float dt) {
    if (traj->finished) return;

    traj->time_elapsed += dt;
    float t = traj->time_elapsed;
    float v = 0.0f;
    float s = 0.0f;

    if (t <= traj->t_acc) {
        // Acceleration
        v = traj->acc * t;
        s = 0.5f * traj->acc * t * t;
        traj->current_acc = traj->dir * traj->acc;
    }
    else if (traj->t_const > 0.0f && t <= traj->t_acc + traj->t_const) {
        // Constant velocity
        v = traj->Vmax;
        s = 0.5f * traj->acc * traj->t_acc * traj->t_acc
            + traj->Vmax * (t - traj->t_acc);
        traj->current_acc = 0.0f;
    }
    else if (t <= traj->t_total) {
        // Deceleration
        float t_dec = t - traj->t_acc - traj->t_const;
        v = traj->Vmax - traj->acc * t_dec;
        s = 0.5f * traj->acc * traj->t_acc * traj->t_acc
            + traj->Vmax * traj->t_const
            + traj->Vmax * t_dec - 0.5f * traj->acc * t_dec * t_dec;
        traj->current_acc = -traj->dir * traj->acc;
    }
    else {
        v = 0.0f;
        s = fabs(traj->target_pos - traj->start_pos);
        traj->current_acc = 0.0f;
        traj->finished = 1;
    }

    traj->current_vel = traj->dir * v;
    traj->current_pos = traj->start_pos + traj->dir * s;
}


