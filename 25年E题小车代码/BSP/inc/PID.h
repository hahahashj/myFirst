#ifndef __PID_H
#define __PID_H

typedef struct {
    float Kp;
    float Ki;
    float Kd;

    float setpoint;
    float integral;
    float prev_error;

    float output_min;
    float output_max;
    float integral_max;
} PID_Controller;

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd, float output_min, float output_max, float integral_max);
float PID_Calculate(PID_Controller *pid, float measured_value);
void PID_Reset(PID_Controller *pid);

#endif