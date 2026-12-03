#include "Check_Task.h"

Control_State_t Control_State;
Mouse_Flag_t Mouse_Flag;
Chassis_State_t Chassis_State;

bool RestUIflag;

int Ready_Buzzer_Flag = 0;
void Check_Init(void)
{
	Chassis_State = Follow;	
}

/*
达妙为什么有时候会疯？
因为我们发给达妙的是一个扭矩，这个扭矩由于不是达妙自身计算出来的，所以是有可能超出范围的，一旦超出范围，就有失控的可能

*/
void Check_Task(void)
{
		
	if(switch_is_down(Rc_Ctrl.rc.s[0]))
	{
		Control_State = STOP;
	}
	else if(switch_is_mid(Rc_Ctrl.rc.s[0]))
	{
		Control_State = MOUSE;
		Chassis_Mouse_Mode();
	}
	else if(switch_is_up(Rc_Ctrl.rc.s[0]))
	{
		Control_State = RC;
		Chassis_RC_Mode();	
	}
	else
	{
		Control_State = STOP;
	}
		
	Ready_Buzzer();	
}

uint8_t GetKeyState(uint16_t keyMask) 
{
    return (Rc_Ctrl.key.v & keyMask) ? 1 : 0;
}

/*******************************************************************************************************
初始化完成提示音
********************************************************************************************************/

void Ready_Buzzer(void)
{
	static int Ready_Buzzer_Time = 0;
	
	if(Ready_Buzzer_Flag == 1)
	{
		Buzzer_On(1,20000);
		
		Ready_Buzzer_Time++;
		
		if(Ready_Buzzer_Time>=20)
		{
			Ready_Buzzer_Flag = 0;
			Ready_Buzzer_Time = 0;
			
			Buzzer_Off();
		}
	}
}



void Chassis_RC_Mode(void)
{
	if(Limit_Min(Rc_Ctrl.rc.ch[4],RC_DEADBAND) != 0)
	{
		Chassis_State = Gyro;	
	}
	
	else 
	{
		Chassis_State = Follow;	
	}

}

void Chassis_Mouse_Mode(void)
{


}

