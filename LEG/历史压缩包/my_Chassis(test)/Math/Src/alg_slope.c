#include "alg_slope.h"

Slope_Mode_t Slope_Mode;
Slope_Data_t Slope_Data;

void Slope_Init(float Increase_Value, float Decrease_Value, Slope_Mode_t Slope_Status)
{
	Slope_Data.Increase_Value = Increase_Value;
	Slope_Data.Decrease_Value = Decrease_Value;
	Slope_Mode = Slope_Status;
}

float Slope_Control(float Now ,float Target)
{
	
	Slope_Data.Now_Real = Now;
	Slope_Data.Target = Target;
	
	   if (Slope_Mode == Slope_First_REAL)
    {
        if ((Slope_Data.Target >= Slope_Data.Now_Real && Slope_Data.Now_Real >= Slope_Data.Now_Planning) || (Slope_Data.Target <= Slope_Data.Now_Real && Slope_Data.Now_Real <= Slope_Data.Now_Planning))
        {
            Slope_Data.Out = Slope_Data.Now_Real;
        }
    }
	
	    if (Slope_Data.Now_Planning > 0.0f)
    {
        if (Slope_Data.Target > Slope_Data.Now_Planning)
        {
            // 正值加速
            if (fabs(Slope_Data.Now_Planning - Slope_Data.Target) > Slope_Data.Increase_Value)
            {
                Slope_Data.Out += Slope_Data.Increase_Value;
            }
            else
            {
                Slope_Data.Out = Slope_Data.Target;
            }
        }
        else if (Slope_Data.Target < Slope_Data.Now_Planning)
        {
            // 正值减速
            if (fabs(Slope_Data.Now_Planning - Slope_Data.Target) > Slope_Data.Decrease_Value)
            {
                Slope_Data.Out -= Slope_Data.Decrease_Value;
            }
            else
            {
                Slope_Data.Out = Slope_Data.Target;
            }
        }
    }
    else if (Slope_Data.Now_Planning < 0.0f)
    {
        if (Slope_Data.Target < Slope_Data.Now_Planning)
        {
            // 负值加速
            if (fabs(Slope_Data.Now_Planning - Slope_Data.Target) > Slope_Data.Increase_Value)
            {
                Slope_Data.Out -= Slope_Data.Increase_Value;
            }
            else
            {
                Slope_Data.Out = Slope_Data.Target;
            }
        }
        else if (Slope_Data.Target > Slope_Data.Now_Planning)
        {
            // 负值减速
            if (fabs(Slope_Data.Now_Planning - Slope_Data.Target) > Slope_Data.Decrease_Value)
            {
                Slope_Data.Out += Slope_Data.Decrease_Value;
            }
            else
            {
                Slope_Data.Out = Slope_Data.Target;
            }
        }
    }
    else
    {
        if (Slope_Data.Target > Slope_Data.Now_Planning)
        {
            // 0值正加速
            if (fabs(Slope_Data.Now_Planning - Slope_Data.Target) > Slope_Data.Increase_Value)
            {
                Slope_Data.Out += Slope_Data.Increase_Value;
            }
            else
            {
                Slope_Data.Out = Slope_Data.Target;
            }
        }
        else if (Slope_Data.Target < Slope_Data.Now_Planning)
        {
            // 0值负加速
            if (fabs(Slope_Data.Now_Planning - Slope_Data.Target) > Slope_Data.Increase_Value)
            {
                Slope_Data.Out -= Slope_Data.Increase_Value;
            }
            else
            {
                Slope_Data.Out = Slope_Data.Target;
            }
        }
    }

    // 善后工作
    Slope_Data.Now_Planning = Slope_Data.Out;
	
	return Slope_Data.Out;

}


