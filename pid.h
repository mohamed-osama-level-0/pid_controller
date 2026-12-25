#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include "types.h"

//Control Modes
#define MANUAL 0
#define AUTOMATIC 1

//Control Direction
#define DIRECT 0
#define REVERSE 1

typedef struct {
    real_t Kp, Ki, Kd;

    real_t integral;      // ITerm: accumulated error over time
    real_t prev_input;    // error from the previous step (for derivative term)

    int initialized;

    real_t integral_min;  // anti-windup clamp (lower bound)
    real_t integral_max;  // anti-windup clamp (upper bound)

    real_t output_min;    // clamp on the final control output (actuator limits)
    real_t output_max;
    
    bool inAuto;          //control method(auto/manual)
    int direction;        //direction(direct or reversed) based on the system
} PIDController;

// Create a PID controller with given gains.
PIDController pid_init(real_t Kp, real_t Ki, real_t Kd);

//set anti-windup and output saturation limits
void pid_set_limits(PIDController *pid,
                     real_t integral_min, real_t integral_max,
                     real_t output_min, real_t output_max);

// Compute the control output for a given error and time step
real_t pid_compute(PIDController *pid, real_t setpoint, real_t input, real_t dt);

// determain control direction
void pid_set_direction(PIDController *pid, int direction);

// changing control mode smoothly
void pid_set_mode(PIDController *pid, int mode, real_t current_input, real_t current_output);

#endif