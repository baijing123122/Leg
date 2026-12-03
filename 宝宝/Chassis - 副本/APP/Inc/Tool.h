#ifndef __TOOL_H
#define __TOOL_H

#include "main.h"
#include "Chassis_Task.h"  
#include "LK_Motor.h"

int16_t Limit_Min(int16_t num,int min);

int16_t Limit(float num, float max, float min);

#endif
