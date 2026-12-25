#include "motor.h"

Motor motor_init(real_t K, real_t tau) {
    Motor m;
    m.K = K;
    m.tau = tau;
    m.velocity = 0.0;
    return m;
}

void motor_update(Motor *m, real_t u, real_t dt) {
    if (m->tau <= 0.0 || dt <= 0.0) {
        return;
    }

    // Euler method: dv/dt = (K*u - v) / tau
    real_t dv_dt = (m->K * u - m->velocity) / m->tau;
    m->velocity += dv_dt * dt;
}

void motor_apply_disturbance(Motor *m, real_t delta_v) {
    m->velocity += delta_v;
}
