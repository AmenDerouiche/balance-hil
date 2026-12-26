/**
 * pid.h - PID controller for the balancing robot.
 *
 * This is the C version of pid_update() in sim/fall.py.
 * It has no HAL and no hardware access on purpose: the same file
 * compiles on the PC (for tests) and on the STM32.
 *
 *   u = kp * theta + ki * integral + kd * omega
 *
 *   theta : tilt angle      [rad]
 *   omega : tilt speed      [rad/s]
 *   u     : motor command   [m/s^2]  (cart acceleration)
 */
#ifndef PID_H
#define PID_H

typedef struct
{
    /* gains (set once in pid_init) */
    float kp;
    float ki;
    float kd;
    float dt;        /* time between two calls [s], e.g. 0.005f */

    /* state (changes on every call) */
    float integral;  /* sum of theta * dt so far */
} pid_ctrl_t;

/* Set the gains and clear the state. Call once before the loop. */
void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float dt);

/* Clear the integral, e.g. after the robot fell over. */
void pid_reset(pid_ctrl_t *pid);

/* One controller step: call exactly every dt seconds.
 * Returns the motor command u. */
float pid_update(pid_ctrl_t *pid, float theta, float omega);

#endif /* PID_H */
