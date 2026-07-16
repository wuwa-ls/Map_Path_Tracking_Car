#ifndef PID_H
#define PID_H

#include <stdint.h>

#define PID_INTEGRAL_BASE_THRESHOLD  10.0f
#define PID_DT_MIN                  0.001f

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_error;
    float integral_limit;
    float output_limit;
    float output_limit_neg;
    float error_threshold;
} pid_controller_t;

extern void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
                     float integral_limit, float output_limit,
                     float output_limit_neg, float error_threshold);

extern float pid_compute(pid_controller_t *pid, float setpoint, float measurement, float dt);

extern void pid_reset(pid_controller_t *pid);

#endif
