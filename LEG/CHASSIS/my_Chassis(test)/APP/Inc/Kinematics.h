#ifndef __KINEMATICS_H
#define __KINEMATICS_H

#define L1 0.15f
#define L4 0.15f
#define L2 0.27f
#define L3 0.27f
#define L5 0.15f

#include "arm_math.h"
#include "Chassis_Task.h"

struct ActualLeg;
struct Joint;
struct VirtualLeg;

void Leg_InverseKinematics(struct ActualLeg *A_L , struct Joint *Joint);

void Leg_ForwardKinematics(struct Joint *Joint , struct ActualLeg *A_L , struct VirtualLeg *V_L );





#endif


