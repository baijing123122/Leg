#include "Chassis_Task.h"

//bz:左腿[0] 右腿[1]
Leg_Current_Situation_t Leg[2];
Feedforward_t M_Compensation[2];

Body_Current_Situation_t Body;

/*
     Forward
	  0       2    DM_8009
            
   1         0   DJI_3508

    1       3    DM_8009
*/

/*

   ___x
  |      A_____E  
  |y   1 /     \ 4    / \
        /       \    / | \
 	   B\ 		/D     |    F0向上为正
 		 \     /       |
        2 \   / 3      |
           \ /
            C
     ----->   逆时针Tp为正
*/

//建立腿长控制器结构体
PID_t Leg_L_Pid;
PID_t Leg_R_Pid;

//防劈叉
PID_t Splits_Pid;

//Roll补偿
PID_t Roll_Pid;

void Chassis_Init(void)
{	
	static float c_0[3],c_1[3];
	
	//bz;位置         速度           加速度
	c_0[0] = 1.6;    c_0[1] = 0.8;  c_0[2] = 0.001;
	c_1[0] = 1.6;    c_1[1] = 0.8;  c_1[2] = 0.001;
	
	//初始化PID
	PID_Init(&Leg_L_Pid,   140, 30, 0,   3800,     0,     200,  0,0,0,0,5,NO_CIRCLE,NONE);
	PID_Init(&Leg_R_Pid,   140, 30, 0,   3800,     0,     200,  0,0,0,0,5,NO_CIRCLE,NONE);
	
	PID_Init(&Splits_Pid,   10,  0, 0,     40,     0,       2,  0,0,0,0,5,NO_CIRCLE,NONE);
	
	PID_Init(&Roll_Pid,    240, 10, 0,     20,     1,       0,  0,0,0,0,5,NO_CIRCLE,NONE);
	
	//初始化前馈
	Feedforward_Init(&M_Compensation[0],80,c_0,0.0001,3,3);
	Feedforward_Init(&M_Compensation[1],80,c_1,0.0001,3,3);
	
	Save_Zero();
	
	Ready_Buzzer_Flag = 1;
}

void Chassis_Task(void)
{
	Chassis_Control();
	Variable_Information_Acquisition();
	Leg_Long_Control();
	LQR();
	Vmc();
	Chassis_Can_Data_Send();
}

/*******************************************************************************************************
底盘控制逻辑
********************************************************************************************************/
void Chassis_Control(void)
{
	if(Controlled_State == RC)
	{
		if(switch_is_down(Rc_Ctrl.rc.s[1]))
		{
			Leg[0].Target_L0 = 0.18;
			Leg[1].Target_L0 = 0.18;
		}
		else if(switch_is_mid(Rc_Ctrl.rc.s[1]))
		{
			Leg[0].Target_L0 = 0.24;
			Leg[1].Target_L0 = 0.24;
		}
		else if(switch_is_up(Rc_Ctrl.rc.s[1]))
		{
			Leg[0].Target_L0 = 0.30;
			Leg[1].Target_L0 = 0.30;
		}
		
		Body.x_speed_t =  Limit_Min(Rc_Ctrl.rc.ch[1],RC_DEADBAND) / RC_X_S;
		Body.yaw_t     =  Limit_Min(Rc_Ctrl.rc.ch[4],RC_DEADBAND) / RC_W_S;
	}
	else if(Controlled_State == MOUSE)
	{
		Leg[0].Target_L0 = 0.18;
		Leg[1].Target_L0 = 0.18;
		
		Body.x_speed_t = 0;
		Body.yaw_t = 0;
	}
	else if(Controlled_State == STOP)
	{
		Leg[0].Target_L0 = Leg[0].L0;
		Leg[0].T_Wheel = 0;
		
		Leg[0].F0 = 0;
		Leg[0].Tp = 0;
		Leg[0].T_A = 0;
		Leg[0].T_E = 0;
		
		Leg[1].Target_L0 = Leg[1].L0;
		Leg[1].T_Wheel = 0;
		
		Leg[1].F0 = 0;
		Leg[1].Tp = 0;
		Leg[1].T_A = 0;
		Leg[1].T_E = 0;
	}
}

/*******************************************************************************************************
获取目标零点
********************************************************************************************************/
void Save_Zero(void)
{
	static int Zero_Time = 0;
	static int Zero_Flag = 0;
	
	while(1)
	{
		if((DM_8009[0].tor <= -3.9f && DM_8009[1].tor>=3.9f) && (DM_8009[2].tor>=3.9f && DM_8009[3].tor<=-3.9f))
		{
			Zero_Time++;
			if(Zero_Time >= 40)
		  {
				Zero_Flag = 1;
		  }
		}
		else
		{
			Zero_Time--;
			if(Zero_Time<=0)
			{
				Zero_Time = 0;
			}
		}

		if(Zero_Flag == 1)
		{
			Save_Pos_Zero(&hcan1,DM_8009[0].id);
			Save_Pos_Zero(&hcan1,DM_8009[1].id);
			Save_Pos_Zero(&hcan2,DM_8009[2].id);
			Save_Pos_Zero(&hcan2,DM_8009[3].id);
		}
		
		Mit_Ctrl(&hcan1,DM_8009[0].id,0,0,0,0,-4,DM8009);
		Mit_Ctrl(&hcan1,DM_8009[1].id,0,0,0,0, 4,DM8009);
		Mit_Ctrl(&hcan2,DM_8009[2].id,0,0,0,0, 4,DM8009);
		Mit_Ctrl(&hcan2,DM_8009[3].id,0,0,0,0,-4,DM8009);
		
		if(Zero_Time>=50)
		{
			Zero_Time = 0;
	    Zero_Flag = 0;
			return;
		}
		
		osDelay(10);
	}
}

/*******************************************************************************************************
整车变量数据获取
********************************************************************************************************/
float wheel_speed = 0;

void Body_X_Speed_Convergence(float *d_x)
{
	if(abs(Body.yaw_t)>=0.1f)
	{
		*d_x = -Wheel_Accel_Fusion.x_v;
	}
	else
	{
		*d_x =  Wheel_Accel_Fusion.x_v;
	}
}

void Body_X_Convergence(float *x)
{
	if(Controlled_State != STOP)
	{
		if(Body.x_speed_t == 0 || (Body.yaw_t !=0 && Body.x_speed_t == 0))
		{
			//进行位置收敛
			if(*x == 0)
			{
				//车体重心补偿
				*x = 0.7;
			}
			*x += wheel_speed*0.004f;
		}
		else
		{
			*x = 0;
		}		
	}
	else
	{
		*x = 0;
	}
}

void Body_Yaw_Convergence(float *Yaw,float *Yaw_Speed)
{
	if(Controlled_State == STOP)
	{
		*Yaw = Body.yaw;
		*Yaw_Speed = 0;
	}
	else if(Controlled_State != STOP)
	{
		if(Body.yaw_t != 0)
		{
			*Yaw = Half_Circle_RADIAN(*Yaw + Body.yaw_t);
			if(Body.yaw_t >0)
			{
				*Yaw_Speed = 1;
			}
			else
			{
				*Yaw_Speed = -1;
			}
		}
		else
		{
			*Yaw_Speed = 0;
		}
	}
}

void Variable_Information_Acquisition(void)
{
	//机体数据获取
	Body.yaw     =  PI*(INS.Yaw/180.0f);
	Body.d_yaw   =  INS.Gyro[2];
	Body.theta   = -PI*(INS.Roll/180.0f);
	Body.d_theta = -INS.Gyro[1];
	
	Body_Yaw_Convergence(&Body.Yaw_Target,&Body.Yaw_Speed_Target);
	
	wheel_speed = ((((double)(Dji_3508[0].speed_rpm)/(268.0f/17.0f))/60.0f)*2*PI*R - (((double)(Dji_3508[1].speed_rpm)/(268.0f/17.0f))/60.0f)*2*PI*R)/2.0f;
	KF_Wheel_Accel_Update(wheel_speed,-INS.MotionAccel_b[0],0.001f);
	
	Body_X_Speed_Convergence(&Body.d_x);
	
	Body_X_Convergence(&Body.x);
	
	//腿部数据获取
	//bz:phi1和phi4都需要分别归一化到域值[0,2PI]和[-PI,PI]
	Leg[0].phi1 = PI + (PI*34.92f/180.0f) - DM_8009[0].pos;
	Leg[0].phi4 = Half_Circle_RADIAN(    -(PI*34.92f/180.0f) - DM_8009[1].pos); 
	Leg[0].d_phi1 = -DM_8009[0].vel;
	Leg[0].d_phi4 = -DM_8009[1].vel;
	Long_Leg_Calc(Leg[0].d_phi1,Leg[0].d_phi4,Leg[0].phi1,Leg[0].phi4,&Leg[0].L0,&Leg[0].phi0,&Leg[0].phi2,&Leg[0].phi3,&Leg[0].d_phi0,&Leg[0].d_L0);
	Leg[0].theta = Leg[0].phi0 - (PI/2.0f) + PI*(INS.Roll/180.0f);
	Leg[0].d_theta = Leg[0].d_phi0 - Body.d_theta;
	Leg[0].F_N = ((10.0f*9.8f)/2.0f)*arm_cos_f32(Leg[0].theta);
	
	Leg[1].phi1 = PI + (PI*34.92f/180.0f) - DM_8009[3].pos;
	Leg[1].phi4 = Half_Circle_RADIAN(    -(PI*34.92f/180.0f) - DM_8009[2].pos); 
	Leg[1].d_phi1 = -DM_8009[3].vel;
	Leg[1].d_phi4 = -DM_8009[2].vel;
	Long_Leg_Calc(Leg[1].d_phi1,Leg[1].d_phi4,Leg[1].phi1,Leg[1].phi4,&Leg[1].L0,&Leg[1].phi0,&Leg[1].phi2,&Leg[1].phi3,&Leg[1].d_phi0,&Leg[1].d_L0);
	Leg[1].theta = Leg[1].phi0 - (PI/2.0f) - PI*(INS.Roll/180.0f);
	Leg[1].d_theta = Leg[1].d_phi0 + Body.d_theta;
	Leg[1].F_N = ((10.0f*9.8f)/2.0f)*arm_cos_f32(Leg[1].theta);
}

/*******************************************************************************************************
腿部长度控制
********************************************************************************************************/
void Leg_Long_Control(void)
{
	if(Controlled_State != STOP)
	{
		PID_Calculate(&Roll_Pid,INS.Pitch,0);
		
		Feedforward_Calculate(&M_Compensation[0],Leg[0].F_N);
		Leg[0].F0 = -PID_Calculate(&Leg_L_Pid,Leg[0].L0,Leg[0].Target_L0) - M_Compensation[0].Output + Roll_Pid.Output;
		
		Feedforward_Calculate(&M_Compensation[1],Leg[1].F_N);
		Leg[1].F0 = -PID_Calculate(&Leg_R_Pid,Leg[1].L0,Leg[1].Target_L0) - M_Compensation[1].Output - Roll_Pid.Output;
	}
}

/*******************************************************************************************************
LQR Controller
********************************************************************************************************/
void LQR(void)
{
	Fitting_K_Calc(Leg[0].L0,Leg[1].L0);
	if(Controlled_State != STOP)
	{
		LQR_Calc(1,Body.x,Body.d_x,Body.yaw,Body.d_yaw,-Leg[0].theta,-Leg[0].d_theta,Leg[1].theta,Leg[1].d_theta,Body.theta,Body.d_theta,&Leg[0].T_Wheel,&Leg[1].T_Wheel,&Leg[0].Tp,&Leg[1].Tp);
//		LQR_Calc(0,0,0,0,0,0,0,0,0,0,0,&Leg[0].T_Wheel,&Leg[1].T_Wheel,&Leg[0].Tp,&Leg[1].Tp);
	}
}

/*******************************************************************************************************
虚拟力映射
********************************************************************************************************/
void Vmc(void)
{
	if(Controlled_State != STOP)
	{
		PID_Calculate(&Splits_Pid,Leg[1].phi0 - (PI - Leg[0].phi0),0);
		VMC_Calc(Leg[0].F0, Leg[0].Tp-Splits_Pid.Output,Leg[0].phi0,Leg[0].phi1,Leg[0].phi2,Leg[0].phi3,Leg[0].phi4,Leg[0].L0,&Leg[0].T_A,&Leg[0].T_E);
		VMC_Calc(Leg[1].F0,-Leg[1].Tp-Splits_Pid.Output,Leg[1].phi0,Leg[1].phi1,Leg[1].phi2,Leg[1].phi3,Leg[1].phi4,Leg[1].L0,&Leg[1].T_A,&Leg[1].T_E);
	}
}

/*******************************************************************************************************
向电机发送消息
********************************************************************************************************/
void Chassis_Can_Data_Send(void)
{
	Mit_Ctrl(&hcan1,DM_8009[0].id,0,0,0,0,Max_Output(Leg[0].T_A,20),DM8009);
	Mit_Ctrl(&hcan1,DM_8009[1].id,0,0,0,0,Max_Output(Leg[0].T_E,20),DM8009);
	Mit_Ctrl(&hcan2,DM_8009[2].id,0,0,0,0,Max_Output(Leg[1].T_E,20),DM8009);
	Mit_Ctrl(&hcan2,DM_8009[3].id,0,0,0,0,Max_Output(Leg[1].T_A,20),DM8009);
	
	osDelay(1);
	
//	Leg[0].A = -Max_Output(((Leg[0].T_Wheel/10.0f)/Kt)*819.2f,16384);
//	Leg[1].A =  Max_Output(((Leg[1].T_Wheel/10.0f)/Kt)*819.2f,16384);
//	Dji_Motor_Ctrl(&hcan1,Leg[1].A,0,Leg[0].A,0);
	Dji_Motor_Ctrl(&hcan1,0,0,0,0);
}

/*******************************************************************************************************
数学运算函数
********************************************************************************************************/
float Max_Output(float num,float max)
{
	if(num>=max)
	{
		return max;
	}
	else if(num<=-max)
	{
		return -max;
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

float Whole_Circle_Angle(float num)
{
	if(num >= 0)
	{
		num = num;
	}
	else if(num < 0)
	{
		num = 360 + num;
	}
	
	return num;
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

float Half_Circle_Angle(float num)
{
	if(num>180&&num<=360)
	{
		num = -180+(num-180);
	}
	else if(num>360)
	{
		num = num -360;
	}
	else if(num<-180&&num>=-360)
	{
		num = 180+(num+180);
	}
	else if(num<-360)
	{
		num = 360 + num;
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
	
