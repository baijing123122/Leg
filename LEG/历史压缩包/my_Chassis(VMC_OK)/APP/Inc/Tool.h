#ifndef __TOOL_H
#define __TOOL_H

#include "main.h"
#include "Chassis_Task.h"  

#define ABS(x)	( (x>0) ? (x) : (-x) )

int16_t Limit_Min(int16_t num,int min);

float Limit(float num, float min, float max);

float Half_Circle_RADIAN(float num);

#endif
