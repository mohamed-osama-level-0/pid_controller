#include "pid.h"

// Helper function
static real_t SetMax_MinLimits(real_t value, real_t min, real_t max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

PIDController pid_init(real_t Kp, real_t Ki, real_t Kd) {
    PIDController pid;
    pid.Kp = Kp;
    pid.Ki = Ki;
    pid.Kd = Kd;

    pid.integral = 0.0;
    pid.prev_input = 0.0;
    pid.initialized = 0;

    pid.integral_min = -1e6;
    pid.integral_max = 1e6;
    pid.output_min = -1e6;
    pid.output_max = 1e6;

    // defult
    pid.inAuto = true;       // auto
    pid.direction = DIRECT;  // direct

    return pid;
}

void pid_set_limits(PIDController *pid,
                     real_t integral_min, real_t integral_max,
                     real_t output_min, real_t output_max) {
    pid->integral_min = integral_min;
    pid->integral_max = integral_max;
    pid->output_min = output_min;
    pid->output_max = output_max;
}

//Direction changing function
void pid_set_direction(PIDController *pid, int direction) {
    // if direction changed, change the sing of the gains
    if (pid->direction != direction) {
        pid->Kp = -(pid->Kp);
        pid->Ki = -(pid->Ki);
        pid->Kd = -(pid->Kd);
        pid->direction = direction;
    }
}

// smooth tarnstion between auto/manual
void pid_set_mode(PIDController *pid, int mode, real_t current_input, real_t current_output) {
    
    if (mode != AUTOMATIC && mode != MANUAL) {
        return;
    }
    
    bool newAuto = (mode == AUTOMATIC);//newAuto is true if AUTOMATIC and false if MANUAl
    
    // when switch from manual to auto (Bumpless Transfer)
    if (newAuto && !pid->inAuto) {
        pid->prev_input = current_input;
        pid->integral = current_output; // ITerm = Output
        
        // to prevent wind-up
        pid->integral = SetMax_MinLimits(pid->integral, pid->integral_min, pid->integral_max);
    }
    pid->inAuto = newAuto;
}

real_t pid_compute(PIDController *pid, real_t setpoint, real_t input, real_t dt) {
    
    // if the program in manual mode, then pid will not be calculated
    if (!pid->inAuto  || dt <= 0.0) {
        return 0.0; 
    }

    real_t error = setpoint - input;

    // Proportional term
    real_t p_term = pid->Kp * error;

    // Integral term 
    pid->integral += (pid->Ki * error * dt);
    pid->integral = SetMax_MinLimits(pid->integral, pid->integral_min, pid->integral_max);
    real_t i_term = pid->integral;

    // Derivative term 
    real_t d_term = 0.0;

    if (!pid->initialized) {
        pid->initialized = 1; //true
    } else {
        real_t dInput = input - pid->prev_input;
        // dinput to limit the derivative kick
        d_term = -pid->Kd * (dInput / dt); 
    }

    pid->prev_input = input;

    // Output
    real_t output = p_term + i_term + d_term;
    output = SetMax_MinLimits(output, pid->output_min, pid->output_max);

    return output;
}
