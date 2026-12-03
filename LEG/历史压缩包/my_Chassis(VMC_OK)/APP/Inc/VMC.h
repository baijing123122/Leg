#ifndef __VMC_H
#define __VMC_H

#include "arm_math.h"
#include "Chassis_Task.h"
#include "Kinematics.h"

struct ActualLeg;
struct Joint;
struct VirtualLeg;

void VMC_Caluate(struct Joint *Joint , struct ActualLeg *A_L , struct VirtualLeg *V_L);



#endif


