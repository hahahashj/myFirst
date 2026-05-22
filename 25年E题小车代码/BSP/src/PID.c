#include "PID.h"

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd, float output_min, float output_max, float integral_max)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->output_min = output_min;
    pid->output_max = output_max;
    pid->integral_max = integral_max;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->setpoint = 0.0f;
}

float PID_Calculate(PID_Controller *pid, float measured_value)
{
    float error = pid->setpoint - measured_value;
    pid->integral += error;

    if (pid->integral > pid->integral_max) {
        pid->integral = pid->integral_max;
    } else if (pid->integral < -pid->integral_max) {
        pid->integral = -pid->integral_max;
    }

    float derivative = error - pid->prev_error;
    float output = pid->Kp * error + pid->Ki * pid->integral + pid->Kd * derivative;

    if (output > pid->output_max) {
        output = pid->output_max;
    } else if (output < pid->output_min) {
        output = pid->output_min;
    }

    pid->prev_error = error;
    return output;
}

void PID_Reset(PID_Controller *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}