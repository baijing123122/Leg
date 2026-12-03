#include "Tool.h"

/*
1.得到电机瞬间转动的角度差

2.这个角度差先/减速比，得到轮子的角度差

3.这个角度差/360 乘上周长
*/




void Motor_To_Wheel(LK_measure_t *LK_measure ,wheel_status_t *wheel_status)
{
	wheel_status->Speed = LK_measure->speed * (PI / 180.0f) * WHEEL_RADIUS; //
	
	wheel_status->Delta_Angle = LK_measure->delta;
									
	wheel_status->Displacement += wheel_status->Delta_Angle / 360.0f * WHEEL_CIRCUMFERENCE;	 //米

}

int16_t Limit(float num, float max, float min)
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
        return (int16_t)num;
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
