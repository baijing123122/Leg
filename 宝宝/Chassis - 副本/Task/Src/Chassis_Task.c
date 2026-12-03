#include "Chassis_Task.h"

chassis_status_t Chassis_Status;

wheel_status_t wheel_status_L;
wheel_status_t wheel_status_R;

PID_t Follow_Pid;
PID_t Gyro_Pid;

/*
Forward

C      B			3				2


D      A   			4				1

(Wheat wheel)

*/

void Chassis_Init(void)
{
		
	//导入常量
	Chassis_Status.current_theta = &INS.Roll;        	//车体倾角
	Chassis_Status.current_omega_Pitch = &INS.Gyro[1]; 		//车体在角速度
	Chassis_Status.current_omega_Yaw = &INS.Gyro[2]; 		//车体在角速度

	wheel_status_L.Displacement = 0;
	wheel_status_R.Displacement = 0;
	LQR_Init();
	PID_Init(&Follow_Pid,      1000,   5,  0,   5.0,     0,1.0,  0,0,0,0,5,ANGLE,NONE);
	PID_Init(&Gyro_Pid,      1000,   5,  0,   5.0,     0,1.0,  0,0,0,0,5,ANGLE,NONE);
	
//	Ready_Buzzer_Flag = 1;
	
}

void Chassis_Task(void)
{
	Chassis_Follow();
	Chassis_Control();

	Chassis_Controller();

//	Chassis_Can_Data_Send();
}

/*******************************************************************************************************
底盘控制逻辑
********************************************************************************************************/

void Chassis_Control(void)
{
	Chassis_Status.Target_V_X= Limit_Min(Rc_Ctrl.rc.ch[1],RC_DEADBAND) / RC_S; //控制底盘的目标速度（X方向上）
	
	if(Control_State == RC)
	{		
		LQR_SetPoint(0,Chassis_Status.Target_V_X,0,0);	
	}
		
	else if(Control_State == MOUSE)
	{		
		Chassis_Status.L_Motor_Out = 0;
		Chassis_Status.R_Motor_Out = 0;
	}
	
	else if(Control_State == STOP)
	{
		Chassis_Status.L_Motor_Out = 0;
		Chassis_Status.R_Motor_Out = 0;
	}
}

/*******************************************************************************************************
底盘随动
********************************************************************************************************/
void Chassis_Follow(void)
{
	
	Chassis_Status.Min_Angle = Yaw_Angle - Yaw_Zero;
	
	if (Chassis_Status.Min_Angle > 180) 
    Chassis_Status.Min_Angle -= 360;
	else if (Chassis_Status.Min_Angle < -180) 
    Chassis_Status.Min_Angle += 360;
		
	if (Chassis_State == Follow)	
	{
		Chassis_Status.V_W_Target = Follow_Pid.Output;
	}
	
	else if (Chassis_State == Gyro)
	{
		Chassis_Status.V_W_Target =  Limit_Min(Rc_Ctrl.rc.ch[4],RC_DEADBAND) / RC_S * 6; // 控制底盘的目标角速度
	}	
	
}

/*******************************************************************************************************
底盘控制器
********************************************************************************************************/
float turn_torque;
void Chassis_Controller(void)
{
	Chassis_Status.current_x = (-wheel_status_L.Displacement + (wheel_status_R.Displacement)) / 2.0f;
	Chassis_Status.current_v = (-wheel_status_L.Speed + (wheel_status_R.Speed)) / 2.0f;

	if(Control_State == RC)
	{	
		LQR_Caluate	(&wheel_status_L , &wheel_status_R , &Chassis_Status);
		PID_Calculate(&Follow_Pid,Chassis_Status.Min_Angle, 0);	
		
		if(Chassis_State == Follow)
		{
			turn_torque = Chassis_Status.V_W_Target ;
		}
		
		else if (Chassis_State == Gyro)
		{
			float target_omega = Chassis_Status.V_W_Target;
			
			PID_Calculate(&Gyro_Pid,Chassis_Status.current_omega_Yaw[0],target_omega);

			turn_torque = Gyro_Pid.Output;

		}
		
        float left_out  = current[0] + turn_torque;
        float right_out = current[1] + turn_torque;  // 符号根据实际转向调整

		Chassis_Status.L_Motor_Out = Limit(left_out , 2048.0f , -2048.0f);
		Chassis_Status.R_Motor_Out = Limit(right_out , 2048.0f , -2048.0f);		
	}
}

/*******************************************************************************************************
向电机发送消息
********************************************************************************************************/
void Chassis_Can_Data_Send(void)
{
	MS_Motor_Control(&hcan2,0x280,Chassis_Status.L_Motor_Out,Chassis_Status.R_Motor_Out,0,0);
	
//	MS_Motor_Control(&hcan2,0x280,0,0,0,0);
}



