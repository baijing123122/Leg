#ifndef __VMC_H
#define __VMC_H

#include "arm_math.h"
#include "Chassis_Task.h"
#include "Kinematics.h"

struct ActualLeg;
struct Joint;
struct VirtualLeg;

void VMC_Caluate_L(struct Joint *Joint , struct ActualLeg *A_L , struct VirtualLeg *V_L_L);

void VMC_Caluate_R(struct Joint *Joint , struct ActualLeg *A_L , struct VirtualLeg *V_L_R);

void VMC_Calc(float F0,float Tp,float phi0,float phi1,float phi2,float phi3,float phi4,float L0,float *Tp1,float *Tp2);


extern float J_T_R_M[2][2];
extern float I_J_T_R_M[2][2];


#endif


