#include "Check_Task.h"

Control_State_t Control_State;
Mouse_Flag_t Mouse_Flag;
Chassis_Mode_t C_M;
Leg_Mode_t L_M;


int Ready_Buzzer_Flag = 0;
void Check_Init(void)
{
	C_M = Follow;	
}

/*
达妙为什么有时候会疯？
因为我们发给达妙的是一个扭矩，这个扭矩由于不是达妙自身计算出来的，所以是有可能超出范围的，一旦超出范围，就有失控的可能

*/
void Check_Task(void)
{
		
	Enable_Motor_Mode(&hcan1,0x01);
	Enable_Motor_Mode(&hcan1,0x02);
	Enable_Motor_Mode(&hcan2,0x03);
	Enable_Motor_Mode(&hcan2,0x04);
	
	if(switch_is_down(Rc_Ctrl.rc.s[0]))
	{
		Control_State = STOP;
	}
	else if(switch_is_mid(Rc_Ctrl.rc.s[0]))
	{
		Control_State = MOUSE;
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

/********************************
***********************************************************************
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
	
	//虚拟腿长度控制

	Leg_RC_Mode();

	
	//底盘运动状态控制
	if(Limit_Min(Rc_Ctrl.rc.ch[4],RC_DEADBAND) != 0) C_M = Gyro;	
	
	else C_M = Forward;
	
	
}

int16_t Last_State,Now_State,Now_State_1,Last_State_1;

uint8_t a;
void Leg_RC_Mode(void)
{
	  a = 3 ;
	
    Now_State = Limit_Min(Rc_Ctrl.rc.ch[2],RC_DEADBAND) / RC_S ;
		Now_State_1 = Limit_Min(Rc_Ctrl.rc.ch[3],RC_DEADBAND) / RC_S ;
	
    if (Now_State == 0 && Last_State == -1){L_M = LOW;}
		
	  if (Now_State == 0 && Last_State == 1) {L_M = HIGH;	}
	
		if (Now_State_1 == 0 && Last_State_1 == 1) {L_M = MIDDLE; }
		
		//这里纯纯是遥控器的问题，没招[笑哭]
    Last_State = Now_State;
    Last_State_1 = Now_State_1;
}
