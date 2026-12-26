/**
 * pid.c - PID controller for the balancing robot.
 * See pid.h for what the values mean.
 */
#include "pid.h"

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float dt)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = dt;
    pid_reset(pid);
}

void pid_reset(pid_ctrl_t *pid)
{
    pid->integral = 0.0f;
}

float pid_update(pid_ctrl_t *pid, float theta, float omega)
{
    /* I part: add up the angle over time (same as in fall.py) */
    pid->integral += theta * pid->dt;

    /* P + I + D. The D part uses omega directly instead of
       (theta - last_theta) / dt: omega is measured, so it is less noisy. */
    return pid->kp * theta
         + pid->ki * pid->integral
         + pid->kd * omega;
}
