#include "Chassis_Task.h"
/*
	
	并腿控制
	
	1.读遥控器 -> 目标速度 V_X_T、V_W_T，目标腿长 Target_L0（0.18/0.24/0.30）
	
	2.读轮毂电机 -> 车体实际速度 v、位移 x
	
	3.读关节电机 -> 得实际关节角 phi1~phi4
	
	4.运动学正解 -> 实际腿坐标 -> 虚拟腿极坐标
	
	5.PID控制腿长 -> 输出轴向力 F0

	6.LQR控制姿态 -> 输出偏摆力矩 Tp , 轮毂电机扭矩
	
	7.VMC -> 将F0，Tp映射为关节力矩 T_A、T_E
	
	8.限幅后CAN发送指令给电机
*/

Chassis_Status_t C_S;
Save_Zero_t S_Z;

Joint_t J_L;
Joint_t J_R;

Actual_Leg_t A_L_L;
Actual_Leg_t A_L_R;

Virtual_Leg_t V_L_L;
Virtual_Leg_t V_L_R;

Wheel_Status_t W_S_L;
Wheel_Status_t W_S_R;

PID_t L_L_Pid;
PID_t L_R_Pid;

/*
     Forward
	  0       2    DM_8009
            
  1           0   DJI_3508

    1       3    DM_8009
*/


/*

   ___x
  |      A_____E  
  |y   1 /  5  \ 4    / \
        /       \    / | \
			 B\ 		  /D     |    F0向上为正
				 \     /       |
        2 \   / 3      |
           \ /
            C
     ----->   逆时针Tp为正
*/


/*******************************************************************************************************
读取基本常量
********************************************************************************************************/
void Chassis_Init(void)
{

	C_S.Yaw     = &INS.Yaw;       //机体偏航角（逆时针为正）
  C_S.d_Yaw   = &INS.Gyro[2];   //机体偏航角速度

	C_S.Pitch   = &INS.Roll;      //机体摆杆角度（顺时针为正）
	C_S.d_Pitch = &INS.Gyro[1];   //机体摆杆角速度
	
	//初始化PID
	PID_Init(&L_L_Pid,   140, 30, 0,   600,     0,     120,  0,0,0,0,5,NO_CIRCLE,NONE);
	PID_Init(&L_R_Pid,   140, 30, 0,   600,     0,     120,  0,0,0,0,5,NO_CIRCLE,NONE);
	
	W_S_L.Displacement = 0;
	W_S_R.Displacement = 0;
	
	Save_Zero();
	
	LQR_Init();
	
	Ready_Buzzer_Flag = 1;
	
}

void Chassis_Task(void)
{

	Chassis_Get_Target(); 
	Get_Wheel_Data();
	Joint_To_Leg();
	Leg_Controller();
	VMC_Control();
	Chassis_Controller();
	Chassis_Data_Send();
}

/*******************************************************************************************************
遥控器设定目标
********************************************************************************************************/
void Chassis_Get_Target(void)
{
	
	if(Control_State == RC)
	{

		C_S.V_X_T =  Limit_Min(Rc_Ctrl.rc.ch[1],RC_DEADBAND) / RC_S ;
		C_S.V_W_T =  Limit_Min(Rc_Ctrl.rc.ch[4],RC_DEADBAND) / RC_S ;	

		Leg_Get_Target();
		
		LQR_SetPoint(0,C_S.V_X_T,0,0,0,0,0,0,0,0);
		
	}
	
	else if(Control_State == MOUSE)
	{
		//我懒得写
	}
	else if(Control_State == STOP)
	{
		C_S.V_X_T = 0;
		C_S.V_W_T = 0;
		
		V_L_L.F0 = 0;
		V_L_L.Tp = 0;

		V_L_R.F0 = 0;
		V_L_R.Tp = 0;
	
		V_L_L.Target_L0 = V_L_L.L0;
		V_L_R.Target_L0 = V_L_R.L0;

	}

}

/*******************************************************************************************************
修改腿长的目标值
********************************************************************************************************/
void Leg_Get_Target(void)
{				
		if (L_M == LOW)
		{
			V_L_L.Target_L0 = 0.18f;
			V_L_R.Target_L0 = 0.18f;
		}
		
		else if (L_M == MIDDLE)
		{
			V_L_L.Target_L0 = 0.24f;
			V_L_R.Target_L0 = 0.24f;
		}
		
		else if (L_M == HIGH)
		{
			V_L_L.Target_L0 = 0.30f;
			V_L_R.Target_L0 = 0.30f;
		}

}

/*******************************************************************************************************
重设零点（确保每次上电零点都不飘）
********************************************************************************************************/
uint32_t Zero_Time;

void Save_Zero(void)
{	
	//初始化
	S_Z = ZERO_STATE_RETRACT;
	Zero_Time = 0;
	
	while (1)
	{
			switch (S_Z)
		{
			case ZERO_STATE_RETRACT:
			{
				 //1.发送数据，让8009收腿
				 Mit_Ctrl(&hcan1, DM_8009[0].id, 0, 0, 0, 0, -4, DM8009);
				 Mit_Ctrl(&hcan1, DM_8009[1].id, 0, 0, 0, 0,  4, DM8009);
				 Mit_Ctrl(&hcan2, DM_8009[2].id, 0, 0, 0, 0,  4, DM8009);
				 Mit_Ctrl(&hcan2, DM_8009[3].id, 0, 0, 0, 0, -4, DM8009);
				 
				 if((DM_8009[0].tor <= -3.9f && DM_8009[1].tor >= 3.9f) && (DM_8009[2].tor >= 3.9f && DM_8009[3].tor <= -3.9f))
				 {
						Zero_Time++;
					 if ( Zero_Time >= 60)
					 {
						 S_Z = ZERO_STATE_SAVE;
					 }
				 }
			
				 else
				 {
					  if (Zero_Time > 0)
						{
							Zero_Time--;
						}							
				 }
				 break;
			}
			
			case ZERO_STATE_SAVE :
			{
				
				 Save_Pos_Zero(&hcan1, DM_8009[0].id);
				 Save_Pos_Zero(&hcan1, DM_8009[1].id);
				 Save_Pos_Zero(&hcan2, DM_8009[2].id);
				 Save_Pos_Zero(&hcan2, DM_8009[3].id);
				
				 Zero_Time++;
				 if (Zero_Time >= 50)
				 {
					 S_Z = ZERO_STATE_RELEASE;
					 Zero_Time = 0;
				 }
				 			 
				return;
			}			
			
			default:
                S_Z = ZERO_STATE_RETRACT;
                Zero_Time = 0;
                return;
			
		}
			osDelay(10);   // 每个循环固定延时10ms
	}
}


/*******************************************************************************************************
读轮毂电机推出车体实际速度 v、位移 x
********************************************************************************************************/
void Get_Wheel_Data(void)
{
	W_S_L.Speed = Dji_3508[1].speed_rpm / DongGuan_GearBox / 60.0f * WHEEL_CIRCUMFERENCE ;
	
	W_S_L.Delta_Angle = Dji_3508[1].Sum_Delta_Angle / DongGuan_GearBox ;
	
	W_S_L.Displacement = W_S_L.Delta_Angle / 360.0f * WHEEL_CIRCUMFERENCE;

	W_S_R.Speed = Dji_3508[0].speed_rpm / DongGuan_GearBox / 60.0f * WHEEL_CIRCUMFERENCE; 
	
	//RPM              /* 电机的转速 */
	//RPM						   /*       输出轴的转速        */
	//RPS				       /*				        转换成每秒           */
	//m/s						   /*				            转换成线速度                  */
	
	W_S_R.Delta_Angle = Dji_3508[0].Sum_Delta_Angle / DongGuan_GearBox ;
	
	W_S_R.Displacement = W_S_R.Delta_Angle / 360.0f * WHEEL_CIRCUMFERENCE ;

	C_S.v = (W_S_R.Speed - W_S_L.Speed) / 2.0f ;
	C_S.x = (W_S_R.Displacement - W_S_L.Displacement) / 2.0f;
	
	//如果没有前进的速度值，我就自己判定底盘没有动（即车体无位移）
	if (C_S.V_X_T == 0)
	{
		C_S.v = 0;
	}
	
	
	
}




/*******************************************************************************************************
读关节电机 -> 得实际关节角 phi1~phi4,实际腿坐标 -> 虚拟腿长和角度，角速度
********************************************************************************************************/
void Joint_To_Leg(void)
{
	J_L.phi1   = PI + (PI*34.92f/180.0f) - DM_8009[0].pos;
	J_L.phi4   = Half_Circle_RADIAN(-(PI*34.92f/180.0f) - DM_8009[1].pos);	
	J_L.d_phi1 = -DM_8009[0].vel;
	J_L.d_phi4 = -DM_8009[1].vel;
	Leg_ForwardKinematics(&J_L, &A_L_L  , &V_L_L);
	
	V_L_L.theta = V_L_L.phi0 - (PI/2.0f) - PI*(C_S.Pitch[0]/180.0f);
	V_L_L.d_theta = V_L_L.d_phi0 + C_S.d_Pitch[0];

	
	J_R.phi1   = PI + (PI*34.92f/180.0f) - DM_8009[3].pos;
	J_R.phi4   = Half_Circle_RADIAN(-(PI*34.92f/180.0f) - DM_8009[2].pos); 
	J_R.d_phi1 = -DM_8009[3].vel;
	J_R.d_phi4 = -DM_8009[2].vel;
	Leg_ForwardKinematics(&J_R, &A_L_R  , &V_L_R);
	
	V_L_R.theta = V_L_R.phi0 - (PI/2.0f) - PI*(C_S.Pitch[0]/180.0f);
	V_L_R.d_theta = V_L_R.d_phi0 - C_S.d_Pitch[0];

	
}		

/*******************************************************************************************************
轮腿控制器 （PID控制腿长 -> 输出轴向力 F0 ，LQR控制姿态 -> 输出偏摆力矩 Tp , 轮毂电机扭矩 ）
********************************************************************************************************/
void Leg_Controller(void)
{
	if (Control_State == RC)
	{
		PID_Calculate(&L_L_Pid,V_L_L.L0,V_L_L.Target_L0);
		PID_Calculate(&L_R_Pid,V_L_R.L0,V_L_R.Target_L0);
		
		LQR_Caluate(&C_S , &V_L_L , &V_L_R);
		
		V_L_L.F0 = -L_L_Pid.Output;
		V_L_R.F0 = -L_R_Pid.Output;
		
//		V_L_L.Tp = torque[2];
//		V_L_R.Tp = torque[3];

	}
	
	else if (Control_State == STOP)
	{
		V_L_L.F0 = 0;
		V_L_R.F0 = 0;
		
		V_L_L.Tp = 0;
		V_L_R.Tp = 0;

	}
	
}


/*******************************************************************************************************
VMC -> 将F0，Tp映射为关节力矩 T_A、T_E
********************************************************************************************************/
void VMC_Control(void)
{
	if(Control_State == RC)
	{	
		VMC_Caluate(&J_L, &A_L_L  , &V_L_L);
		VMC_Caluate(&J_R, &A_L_R  , &V_L_R);
	}
}

/*******************************************************************************************************
底盘控制器（将PID和LQR算出的力矩进行结合）
********************************************************************************************************/
void Chassis_Controller(void)
{
	if(Control_State == RC)
	{			
		C_S.DM8009_1_Out = A_L_L.T_A;
		C_S.DM8009_2_Out = A_L_L.T_E;
		
		C_S.DM8009_3_Out = A_L_R.T_E;
		C_S.DM8009_4_Out = A_L_R.T_A;
		
//		C_S.Dji3508_L_Out = current[0];
//		C_S.Dji3508_R_Out = current[1];
	}

	else if (Control_State == STOP)
	{	
			
		C_S.DM8009_1_Out = 0;
		C_S.DM8009_2_Out = 0;
			
		C_S.DM8009_3_Out = 0;
		C_S.DM8009_4_Out = 0;			
		
		C_S.Dji3508_L_Out = 0;
		C_S.Dji3508_R_Out = 0;

	}
}

/*******************************************************************************************************
向电机发送消息
********************************************************************************************************/
void Chassis_Data_Send(void)
{
//	Mit_Ctrl(&hcan1,DM_8009[0].id,0,0,0,0,0,DM8009);
//	Mit_Ctrl(&hcan1,DM_8009[1].id,0,0,0,0,0,DM8009);

//	Mit_Ctrl(&hcan2,DM_8009[2].id,0,0,0,0,0,DM8009);
//	Mit_Ctrl(&hcan2,DM_8009[3].id,0,0,0,0,0,DM8009);

	Mit_Ctrl(&hcan1,DM_8009[0].id,0,0,0,0,Limit(C_S.DM8009_1_Out,-20,20),DM8009);
	Mit_Ctrl(&hcan1,DM_8009[1].id,0,0,0,0,Limit(C_S.DM8009_2_Out,-20,20),DM8009);
	
	Mit_Ctrl(&hcan2,DM_8009[2].id,0,0,0,0,Limit(C_S.DM8009_3_Out,-20,20),DM8009);
	Mit_Ctrl(&hcan2,DM_8009[3].id,0,0,0,0,Limit(C_S.DM8009_4_Out,-20,20),DM8009);
	
	
	Dji_Motor_Ctrl(&hcan1,C_S.Dji3508_L_Out,0,C_S.Dji3508_R_Out,0);	
}


