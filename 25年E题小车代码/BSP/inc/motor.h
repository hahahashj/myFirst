#ifndef __MOTOR_H
#define __MOTOR_H

#include "board.h"
#include "bsp_motor_hallencoder.h"
#include "PID.h"

void Car_Init(void);
void Car_Go(int speed);
void Car_Back(int speed);
void Car_Left(int speed);
void Car_Right(int speed);
void Car_Stop(void);
void Car_Set_Speed(int left_speed, int right_speed);

#endif