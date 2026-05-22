#include "motor.h"
#include "board.h"

static PID_Controller pid_left;
static PID_Controller pid_right;

void Car_Init(void)
{
    PID_Init(&pid_left, 1.2, 0.1, 0.01, -9999, 9999, 1000);
    PID_Init(&pid_right, 1.2, 0.1, 0.01, -9999, 9999, 1000);
}

void Car_Go(int speed)
{
    Car_Set_Speed(speed, speed);
}

void Car_Back(int speed)
{
    Car_Set_Speed(-speed, -speed);
}

void Car_Left(int speed)
{
    Car_Set_Speed(-speed, speed);
}

void Car_Right(int speed)
{
    Car_Set_Speed(speed, -speed);
}

void Car_Stop(void)
{
    Motor_Stop();
}

void Car_Set_Speed(int left_speed, int right_speed)
{
    // pid_left.setpoint = left_speed;
    // pid_right.setpoint = right_speed;

    // int left_pwm = PID_Calculate(&pid_left, Motor_Get_Encoder(0));
    // int right_pwm = PID_Calculate(&pid_right, Motor_Get_Encoder(1));

    // Motor_Set_PWM(-left_pwm, -right_pwm);
    Motor_Set_PWM(right_speed, left_speed);
}