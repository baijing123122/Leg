#ifndef __VMC_H
#define __VMC_H

#include "main.h"

#include "arm_math.h"
#include "Chassis_Task.h"

//大腿长度(1 4)
#define Thigh_L  0.15f //单位 m
//小腿长度(2 3)
#define Calf_L   0.27f //单位 m
//跨的长度
#define Joint_L  0.15f //单位 m

void VMC_Calc(float F0,float Tp,float phi0,float phi1,float phi2,float phi3,float phi4,float L0,float *Tp1,float *Tp2);

void Inverse_VMC_Calc(float Tp1,float Tp2,float phi0,float phi1,float phi2,float phi3,float phi4,float L0,float *Inverse_F0,float *Inverse_Tp);

void Long_Leg_Calc(float d_phi1,float d_phi4,float phi1, float phi4, float *L0, float *phi0,float *phi2,float *phi3,float *d_phi0,float *d_L0);

void Inverse_Kinematics_Calc(float L0,float phi0,float *Inverse_phi1,float *Inverse_phi4);
	
#endif
