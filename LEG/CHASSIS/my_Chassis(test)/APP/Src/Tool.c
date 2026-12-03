#include "Tool.h"

/*******************************************************************************************************
最大输出限制
********************************************************************************************************/
float Max_Output(float num,float max)
{
	if(num>=max) return max;
	else if(num<=-max) return -max;
	else return num;
}

/*******************************************************************************************************
最小输出限制
********************************************************************************************************/
float Min_Output(float num,float min)
{
	if(num>=min) return num;
	else return min;
}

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
float Limit_Min_float(float num,float min)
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

float Find_Min_RADIAN(float measure, float ref)
{
	static float a = 0,b = 0;
	
	static float min;
	
	if(measure>0 && ref<0)
	{
		a=2*PI-measure+ref;
		b=ref-measure;
		(a<-b)?(min=a):(min=b);
	}
	else if(measure<0 && ref>0)
	{
		a=-2*PI-measure+ref;
		b=ref-measure;
		(-a<b)?(min=a):(min=b);
	}
	else
	{
		min = ref - measure;
	}
	
	return min;
}

float Find_Min_Angle(float measure, float ref)
	{
	static float a = 0,b = 0;
	
	static float min;
	
	if(measure>0 && ref<0)
	{
		a=360-measure+ref;
		b=ref-measure;
		(a<-b)?(min=a):(min=b);
	}
	else if(measure<0 && ref>0)
	{
		a=-360-measure+ref;
		b=ref-measure;
		(-a<b)?(min=a):(min=b);
	}
	else
	{
		min = ref - measure;
	}
	
	return min;
}



