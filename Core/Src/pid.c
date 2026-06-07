#include "pid.h"
#include <math.h>

/*
 * Initialize pid controller with gains and limits.
 * integral_limit: max absolute value of integral term
 * output_limit:   max positive output
 * output_limit_neg: max negative output absolute value
 * error_threshold: integral separation threshold factor
 */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit,
              float output_limit_neg, float error_threshold)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral_limit = integral_limit;
    pid->output_limit = output_limit;
    pid->output_limit_neg = output_limit_neg;
    pid->error_threshold = error_threshold;
}

/*
 * Positional pid computation with integral separation and asymmetric output clamping.
 * Output clamped to [ -output_limit_neg, output_limit ].
 */
float pid_compute(pid_controller_t *pid, float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;
    float proportional = pid->kp * error;

    float threshold = fabsf(setpoint) * pid->error_threshold + PID_INTEGRAL_BASE_THRESHOLD;

    if (fabsf(error) > threshold)
    {
        pid->integral = 0.0f;
    }
    else
    {
        pid->integral += pid->ki * error * dt;
        if (pid->integral > pid->integral_limit)
            pid->integral = pid->integral_limit;
        else if (pid->integral < -pid->integral_limit)
            pid->integral = -pid->integral_limit;
    }

    float derivative = 0.0f;
    if (dt > PID_DT_MIN)
    {
        derivative = pid->kd * (error - pid->prev_error) / dt;
    }
    pid->prev_error = error;

    float output = proportional + pid->integral + derivative;
    if (output > pid->output_limit)
        output = pid->output_limit;
    else if (output < -pid->output_limit_neg)
        output = -pid->output_limit_neg;

    return output;
}

/* reset pid integral and previous error to zero */
void pid_reset(pid_controller_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}
