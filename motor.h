#ifndef MOTOR_H
#define MOTOR_H

#include "types.h"

// Simple first-order DC motor model: dv/dt = (K*u - v) / tau
typedef struct {
    real_t K;         // motor gain
    real_t tau;       // time constant
    real_t velocity;  // current velocity
} Motor;

// Initialize motor with gain K and time constant tau
Motor motor_init(real_t K, real_t tau);

// Update motor velocity for one time step
void motor_update(Motor *m, real_t u, real_t dt);

// Apply a sudden load disturbance by changing velocity directly
void motor_apply_disturbance(Motor *m, real_t delta_v);

#endif