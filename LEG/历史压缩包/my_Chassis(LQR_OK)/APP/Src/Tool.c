#include "Tool.h"

float Limit(float num, float min, float max)
{
    if (num > max)
    {
        return max;
    }
    else if (num < min)
    {
        return min;
    }
    else
    {
        return num;
    }
}

int16_t Limit_Min(int16_t num,int min)
{
	if(num<-min || num>min)
	{
		return num;
	}
	else
	{
		return 0;
	}
}

float Half_Circle_RADIAN(float num)
{
	if(num >= PI)
	{
		num = num - 2*PI;
	}
	else if(num <= -PI)
	{
		num = num + 2*PI;
	}
	
	return num;
}
