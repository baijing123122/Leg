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

//防劈叉PID
PID_t Splits_Pid;

//转向PID
PID_t Turn_Pid;


PID_t Roll_Pid;

Feedforward_t L_L_FF;
Feedforward_t L_R_FF;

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

//右腿变高，ROll轴是 -2，3
//左腿变高，ROll轴是,-42
/*******************************************************************************************************
读取基本常量
********************************************************************************************************/
void Chassis_Init(void)
{
	//初始化PID	
	PID_Init(&L_L_Pid,   140, 0, 0,  	1200,     0,     100,  0,0,0,0,0,NO_CIRCLE,NONE);
	PID_Init(&L_R_Pid,   140, 0, 0,   1200,     0,     100,  0,0,0,0,0,NO_CIRCLE,NONE);
	
	
	//Roll轴PID，让两条腿更同步
	PID_Init(&Roll_Pid,  10, 0, 0,   1.0,     0.1,       0,  0,0,0,0,0,NO_CIRCLE,NONE);
	
	PID_Init(&Splits_Pid,   10,  0, 0,     40,     0,       2,  0,0,0,0,0,NO_CIRCLE,NONE);

	PID_Init(&Turn_Pid,   10,  0, 0,     40,     0,       0,  0,0,0,0,0,NO_CIRCLE,NONE);

	
	float Feedforward_L_L[3] = {1.0f, 0.0f, 0.0f};
	Feedforward_Init(&L_L_FF,60,Feedforward_L_L,0.05f,1.0f,1.0f);

	float Feedforward_L_R[3] = {1.0f, 0.0f, 0.0f};
	Feedforward_Init(&L_R_FF,60,Feedforward_L_R,0.05f,1.0f,1.0f);
	
	Save_Zero();
	
	Ready_Buzzer_Flag = 1;
	
}

static uint32_t last_cnt = 0;
float  dt;  // dt 单位为秒
// dt * 1000 即为毫秒数


void Chassis_Task(void)
{
	Chassis_Get_Target();  //获取目标值
	Get_Chassis_Data();    //获取底盘的数据
	Joint_To_Leg();        //通过关节电机的编码器值（实际腿）算出虚拟腿的值 
	
	Leg_Controller();
	VMC_Control();
	Chassis_Controller();
	Chassis_Data_Send();
	
	dt = DWT_GetDeltaT(&last_cnt);
	
	
}

float wheel_speed = 0;
float Kal_dt;
/*******************************************************************************************************
获取车体数据
********************************************************************************************************/
void Get_Chassis_Data(void)
{		
	W_S_L.Speed = Dji_3508[1].speed_rpm / DongGuan_GearBox / 60.0f * WHEEL_CIRCUMFERENCE ;
	//往电池架方向行进，速度为负
	
	W_S_R.Speed = Dji_3508[0].speed_rpm / DongGuan_GearBox / 60.0f * WHEEL_CIRCUMFERENCE; 	
	//往电池架方向行进，速度为正
	wheel_speed = (W_S_R.Speed - W_S_L.Speed) / 2.0f ;
	//规定电池架方向为正方向
	
	Kal_dt = DWT_GetDeltaT(&Wheel_Accel_Fusion.dt);
	
	//用卡尔曼滤波，将陀螺仪和轮速得到的值结合，算出一个更符合实际的值
	KF_Wheel_Accel_Update(wheel_speed,-INS.MotionAccel_b[0],Kal_dt);
	
//	KF_Wheel_Accel_Update(wheel_speed,-INS.MotionAccel_b[0],0.0001f);
	
  //将卡尔曼滤波的值提取出来（卡尔曼得到的速度值）
	Body_X_Speed_Convergence(&C_S.d_x);
	
	//通过卡尔曼滤波的值算出实际位移(近似的)
	Body_X_Convergence();
	
	Body_Yaw_Convergence(); //通过Yaw的目标值选择出d_Yaw

}

/*******************************************************************************************************
读关节电机 -> 得实际关节角 phi1~phi4,实际腿坐标 -> 虚拟腿长和角度，角速度
********************************************************************************************************/
void Joint_To_Leg(void)
{
	C_S.Yaw     = PI*(INS.Yaw/180.0f);       	//机体偏航角（逆时针为正）
  C_S.d_Yaw   = INS.Gyro[2];   							//机体偏航角速度

	C_S.Pitch   = -PI*(INS.Roll/180.0f);      //机体摆杆角度（顺时针为正）
	C_S.d_Pitch = -INS.Gyro[1];   						//机体摆杆角速度

	J_L.phi1   = PI + (PI*34.92f/180.0f) - DM_8009[0].pos;
	J_L.phi4   = Half_Circle_RADIAN(-(PI*34.92f/180.0f) - DM_8009[1].pos);	
	J_L.d_phi1 = -DM_8009[0].vel;
	J_L.d_phi4 = -DM_8009[1].vel;
	Leg_ForwardKinematics(&J_L, &A_L_L  , &V_L_L); //	
	
	V_L_L.theta = V_L_L.phi0 - (PI/2.0f) + PI*(INS.Roll/180.0f);
	V_L_L.d_theta = V_L_L.d_phi0 - C_S.d_Pitch;
	V_L_L.F_N = ((10.0f*9.8f)/2.0f)*arm_cos_f32(V_L_L.theta);

	J_R.phi1   = PI + (PI*34.92f/180.0f) - DM_8009[3].pos;
	J_R.phi4   = Half_Circle_RADIAN(-(PI*34.92f/180.0f) - DM_8009[2].pos); 
	J_R.d_phi1 = -DM_8009[3].vel;
	J_R.d_phi4 = -DM_8009[2].vel;
	Leg_ForwardKinematics(&J_R, &A_L_R  , &V_L_R);
	
	V_L_R.theta = V_L_R.phi0 - (PI/2.0f) - PI*(INS.Roll/180.0f);
	V_L_R.d_theta = V_L_R.d_phi0 + C_S.d_Pitch;
	V_L_R.F_N = ((10.0f*9.8f)/2.0f)*arm_cos_f32(V_L_R.theta);
	
}	

/*******************************************************************************************************
遥控器设定目标
********************************************************************************************************/
void Chassis_Get_Target(void)
{
	
	if(Control_State == RC)
	{

		C_S.RC_V_x_t = Limit_Min_float(Rc_Ctrl.rc.ch[1],RC_DEADBAND) / RC_X ;	
																																						
		C_S.RC_Yaw_t = Limit_Min_float(Rc_Ctrl.rc.ch[4],RC_DEADBAND)  / RC_Yaw;	

		Leg_Get_Target();

		LQR_Set_Target(0,C_S.RC_V_x_t,C_S.Yaw_t,C_S.d_Yaw_t,0,0,0,0,0,0);

	}
	
	else if(Control_State == MOUSE)
	{

		C_S.RC_V_x_t =0; 		
		C_S.RC_Yaw_t =0;		
		
		V_L_L.F0 = 0;
		V_L_L.Tp = 0;

		V_L_R.F0 = 0;
		V_L_R.Tp = 0;
	
		V_L_L.Target_L0 = V_L_L.L0;
		V_L_R.Target_L0 = V_L_R.L0;
	}
	else if(Control_State == STOP)
	{

		C_S.RC_V_x_t =0; 		
		C_S.RC_Yaw_t =0;		
		
		V_L_L.F0 = 0;
		V_L_L.Tp = 0;

		V_L_R.F0 = 0;
		V_L_R.Tp = 0;
	
		V_L_L.Target_L0 = V_L_L.L0;
		V_L_R.Target_L0 = V_L_R.L0;
	}
}




	

/*******************************************************************************************************
轮腿控制器 （PID控制腿长 -> 输出轴向力 F0 ，LQR控制姿态 -> 输出偏摆力矩 Tp , 轮毂电机扭矩 ）
********************************************************************************************************/
void Leg_Controller(void)
{
		//求实时K矩阵
	Original_To_Real_K(V_L_L.L0 , V_L_R.L0);	
	
	if (Control_State == RC)
	{
		
	  PID_Calculate(&Roll_Pid,INS.Pitch,0);

		PID_Calculate(&Splits_Pid,V_L_R.phi0 - (PI - V_L_L.phi0),0);
		
//	PID_Calculate(&Turn_Pid,C_S.d_Yaw,C_S.d_Yaw_t);

		Feedforward_Calculate(&L_L_FF,V_L_L.F_N);
		Feedforward_Calculate(&L_R_FF,V_L_R.F_N);
		
		PID_Calculate(&L_L_Pid,V_L_L.L0,V_L_L.Target_L0);
		PID_Calculate(&L_R_Pid,V_L_R.L0,V_L_R.Target_L0);
		
		
	  LQR_Caluate(&C_S , &V_L_L , &V_L_R , STATIC);
//	LQR_Caluate(&C_S , &V_L_L , &V_L_R , CHANGE);
		
		V_L_L.F0 = - L_L_Pid.Output - L_L_FF.Output + Roll_Pid.Output;
		V_L_R.F0 = - L_R_Pid.Output - L_R_FF.Output - Roll_Pid.Output;
		
	  V_L_L.Tp = torque[2];
	  V_L_R.Tp = torque[3];
			
//	V_L_L.Tp = 0;
//	V_L_R.Tp = 0;

		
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
		VMC_Caluate_L(&J_L, &A_L_L  , &V_L_L);
		VMC_Caluate_R(&J_R, &A_L_R  , &V_L_R);
		
	}
}

/*******************************************************************************************************
底盘控制器（将PID和LQR算出的力矩进行结合）
********************************************************************************************************/
void Chassis_Controller(void)
{
	if(Control_State == RC)
	{			
		C_S.DM8009_1_Out = Limit(A_L_L.T_A,-20,20);
		C_S.DM8009_2_Out = Limit(A_L_L.T_E,-20,20);
		
		C_S.DM8009_3_Out = Limit(A_L_R.T_E,-20,20);
		C_S.DM8009_4_Out = Limit(A_L_R.T_A,-20,20);
		
		C_S.Dji3508_L_Out = -Limit(current[0],-16000,16000);
		C_S.Dji3508_R_Out =  Limit(current[1],-16000,16000);
		
	}

	else 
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
	
	Mit_Ctrl(&hcan1,DM_8009[0].id,0,0,0,0,C_S.DM8009_1_Out,DM8009);
	Mit_Ctrl(&hcan1,DM_8009[1].id,0,0,0,0,C_S.DM8009_2_Out,DM8009);
	
	Mit_Ctrl(&hcan2,DM_8009[2].id,0,0,0,0,C_S.DM8009_3_Out,DM8009);
	Mit_Ctrl(&hcan2,DM_8009[3].id,0,0,0,0,C_S.DM8009_4_Out,DM8009);
	
	osDelay(1);
	
	Dji_Motor_Ctrl(&hcan1,C_S.Dji3508_R_Out,0,C_S.Dji3508_L_Out,0);	
		
//	Dji_Motor_Ctrl(&hcan1,0,0,0,0);	

}

/*****************************************************************************************************************************************************************************************************
*************************************************************************************FUCTION*********************************************************************************************************
*****************************************************************************************************************************************************************************************************/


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

//将卡尔曼滤波的值提取出来（卡尔曼得到的速度值）
void Body_X_Speed_Convergence(float *d_x)
{	
	*d_x =  Wheel_Accel_Fusion.x_v;
}


//如果说是运动状态，就是非定位状态，就关闭位置环，不算位移
//如果是C_S.RC_V_x_t == 0 ，即是静止状态，此时会通过算出位移量来开启位置环控制，让它可以控制的更死

//由于车体的中心不在正中间，
uint8_t locked_x;
void Body_X_Convergence(void)
{
	if(Control_State != STOP)
	{
			//此时是运动状态
		if(fabs(C_S.RC_V_x_t) >=0.05f)
		{
			C_S.x = 0;
			locked_x = 0;
		}
		
		else if((fabs(C_S.RC_V_x_t) <= 0.05f && fabs(C_S.d_x)<=0.2f) || locked_x) //开启机体定位
		{
			locked_x = 1;
			
//			if(C_S.x == 0)
//			{
//				//车体重心补偿
//				C_S.x = 0.5f;
//			}
			
			//算出停止输出目标速度后的累计位移，加入位置环加强控制
			C_S.x += C_S.d_x * 0.002f;
		}
				
	}
	
	else 
	{

		C_S.x = 0;
		locked_x = 0;
	}

}


float yaw_accumulator = 0.0f;   // 独立累加变量，专门存目标角度

void Body_Yaw_Convergence(void)
{
    if (Control_State == STOP)
    {
        C_S.Yaw_t   = C_S.Yaw;
        C_S.d_Yaw_t = 0;
        yaw_accumulator = C_S.Yaw;      // 停止时重置
    }
    else if (Control_State == RC)
    {
        // 完全照搬第二版的逻辑
        if (C_S.RC_Yaw_t != 0)           // 摇杆非零
        {
            // 累加并折返到 [-PI, PI]（跟第二版的 Half_Circle_RADIAN 一样）
            yaw_accumulator = Half_Circle_RADIAN(yaw_accumulator + C_S.RC_Yaw_t);
            
            // 目标角速度固定 ±1（跟第二版完全一样）
            if (C_S.RC_Yaw_t > 0)
                C_S.d_Yaw_t = 1;
            else
                C_S.d_Yaw_t = -1;
        }
        else                             // 摇杆回中
        {
            C_S.d_Yaw_t = 0;             // 速度归零，角度保持不动
            // 注意：这里不修改 yaw_accumulator，所以角度锁死在当前位置
        }
        
        // 把累加器值赋给目标角度
        C_S.Yaw_t = yaw_accumulator;
    }
    else   // MOUSE 或其他状态
    {
        C_S.Yaw_t   = C_S.Yaw;
        C_S.d_Yaw_t = 0;
        yaw_accumulator = C_S.Yaw;
    }
}


//    static uint8_t yaw_locked = 0;      // 0: 未锁存，1: 已锁存

//    if (Control_State == STOP)
//    {
//        C_S.Yaw_t   = C_S.Yaw;
//        C_S.d_Yaw_t = 0;
//        yaw_locked  = 0;                // 停止状态复位锁存标志
//    }
//    else if (Control_State == RC)
//    {
//        if (C_S.RC_Yaw_t == 0)          // 滑轮未动
//        {
//            if (!yaw_locked)            // 第一次进入未动状态 → 锁存当前角度
//            {
//                locked_yaw_target = C_S.Yaw;
//                yaw_locked = 1;
//            }
//            // 使用锁存后的固定目标角度
//            C_S.Yaw_t   = locked_yaw_target;
//            C_S.d_Yaw_t = 0;
//        }
//        else                            // 滑轮动了
//        {
//            yaw_locked = 0;             // 清除锁存，下次未动时会重新记录

//            // 速度部分保持您的原始逻辑（暂不修改）
//            if (C_S.RC_Yaw_t > 0)
//                C_S.d_Yaw_t = 1;
//            else
//                C_S.d_Yaw_t = -1;

//            C_S.Yaw_t = C_S.RC_Yaw_t;
//        }
//    }
//    else
//    {
//        // 其他未知状态的安全处理
//        C_S.Yaw_t   = C_S.Yaw;
//        C_S.d_Yaw_t = 0;
//        yaw_locked  = 0;
//    }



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
				 Mit_Ctrl(&hcan1, DM_8009[0].id, 0, 0, 0, 0, -4.0f, DM8009);
				 Mit_Ctrl(&hcan1, DM_8009[1].id, 0, 0, 0, 0,  4.0f, DM8009);
				 Mit_Ctrl(&hcan2, DM_8009[2].id, 0, 0, 0, 0,  4.0f, DM8009);
				 Mit_Ctrl(&hcan2, DM_8009[3].id, 0, 0, 0, 0, -4.0f, DM8009);
				 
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
