#include "Gimbal_Task.h"

Gimbal_Status_t Gimbal_Status;

//建立控制器结构体
PID_t Pitch_P_Pid;
PID_t Pitch_S_Pid;
PID_t Yaw_P_Pid;
PID_t Yaw_S_Pid;

Feedforward_t Pitch_FF;
Feedforward_t Yaw_FF;

void Gimbal_Task(void)
{
	Gimbal_Get_Target();
	Gimbal_Control();
	Gimbal_Target_Limit();
	Gimbal_Controller();
	Gimbal_Can_Data_Send();
}

void Gimbal_Init(void)
{
	Gimbal_Status.Pitch_Position = &INS.Roll; //其实就是Pitch，但我还不知道为什么要定义成Roll（王工已经写好了，改不了名字（无奈）） //度
	Gimbal_Status.Pitch_Omega = &INS.Gyro[1]  ; //rad/s
	Gimbal_Status.Yaw_Position = &INS.Yaw;
	Gimbal_Status.Yaw_Omega = &INS.Gyro[2];

	PID_Init(&Pitch_P_Pid,  10000,  10,  0,    65,     0,    0,  0,0,0,0,0,ANGLE,NONE);
	PID_Init(&Pitch_S_Pid,  10000,  20,  0,    15,     0.0,  0,  0,0,0,0,0,NO_CIRCLE,NONE);
	PID_Init(&Yaw_P_Pid,    10000,  10,  0,    65,     0,    5,  0,0,0,0,0,ANGLE,NONE);
	PID_Init(&Yaw_S_Pid,    10000,  20,  0,    15,     0.0,  0,  0,0,0,0,0,NO_CIRCLE,NONE);
//	PID_Init(&Follow_Pid,      50,   5,  0,   1.0,     0,0,  0,0,0,0,5,ANGLE,NONE);

	Gimbal_Status.Pitch_Target = Gimbal_Status.Pitch_Position[0];
	Gimbal_Status.Yaw_Target   = Gimbal_Status.Yaw_Position[0];

//	Ready_Buzzer_Flag = 1;
} 

void Gimbal_Get_Target(void)
{
	if(Control_State == RC)
	{
		Gimbal_Status.Rc_Pitch = Limit_Min(Rc_Ctrl.rc.ch[3],RC_DEADBAND);
		Gimbal_Status.Rc_Yaw   = Limit_Min(Rc_Ctrl.rc.ch[2],RC_DEADBAND);
	}
	else if(Control_State == MOUSE)
	{
		Gimbal_Status.Rc_Pitch = Rc_Ctrl.mouse.y;
		Gimbal_Status.Rc_Yaw   = Rc_Ctrl.mouse.x;
	}
	else if(Control_State == STOP)
	{
		Gimbal_Status.Rc_Pitch = 0;
		Gimbal_Status.Rc_Yaw   = 0;
	}
}

float real;
void Gimbal_Control(void)
{
		if(Control_State == RC)
	{
		Gimbal_Status.Pitch_Target += RC_PITCH_SENSITIVITY*Gimbal_Status.Rc_Pitch; 
		Gimbal_Status.Yaw_Target   += -RC_YAW_SENSITIVITY *Gimbal_Status.Rc_Yaw;
	}
	else if(Control_State == MOUSE)
	{
		Gimbal_Status.Pitch_Target += MOUSE_PITCH_SENSITIVITY*Gimbal_Status.Rc_Pitch;
		Gimbal_Status.Yaw_Target   += -MOUSE_YAW_SENSITIVITY*Gimbal_Status.Rc_Yaw;
	}
	else if(Control_State == STOP)
	{
		
		Gimbal_Status.Pitch_Target = Gimbal_Status.Pitch_Position[0]; //角度值
		Gimbal_Status.Yaw_Target   = Gimbal_Status.Yaw_Position[0];
		
		Gimbal_Status.Pitch_Motor_Out = 0;
		Gimbal_Status.Yaw_Motor_Out   = 0;
	}
}

void Gimbal_Target_Limit(void)
{
	if(Gimbal_Status.Yaw_Target>180) 
	{
		Gimbal_Status.Yaw_Target-= 360;
	}
	if(Gimbal_Status.Yaw_Target<-180) 
	{
		Gimbal_Status.Yaw_Target+= 360;
	}
	
	if(Gimbal_Status.Pitch_Target>PITCH_UP_LIMIT_POSITION)
	{
		Gimbal_Status.Pitch_Target = PITCH_UP_LIMIT_POSITION;
	}
	else if(Gimbal_Status.Pitch_Target<PITCH_DOWN_LIMIT_POSITION)
	{
		Gimbal_Status.Pitch_Target = PITCH_DOWN_LIMIT_POSITION;
	}
}

void Gimbal_Controller(void)
{
	if(Control_State != STOP)
	{
		PID_Calculate(&Pitch_P_Pid,Gimbal_Status.Pitch_Position[0],Gimbal_Status.Pitch_Target);
		PID_Calculate(&Pitch_S_Pid,Gimbal_Status.Pitch_Omega[0] / PI * 180.0f  ,Pitch_P_Pid.Output);
		
		PID_Calculate(&Yaw_P_Pid,Gimbal_Status.Yaw_Position[0],Gimbal_Status.Yaw_Target); //6020用角度制
		PID_Calculate(&Yaw_S_Pid,Gimbal_Status.Yaw_Omega[0] / PI * 180.0f,Yaw_P_Pid.Output); //（在速度环里加前馈）
		
		Feedforward_Calculate(&Pitch_FF,Pitch_S_Pid.Output);
		Feedforward_Calculate(&Yaw_FF,Yaw_S_Pid.Output);
		
		Gimbal_Status.Pitch_Motor_Out = Pitch_S_Pid.Output + Pitch_FF.Output;
		Gimbal_Status.Yaw_Motor_Out   = Yaw_S_Pid.Output + Yaw_FF.Output;
	}
}

void Gimbal_Can_Data_Send(void)
{
	Dji_Motor_Ctrl(&hcan1,0x1FF,Gimbal_Status.Yaw_Motor_Out,Gimbal_Status.Pitch_Motor_Out,0,0);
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
