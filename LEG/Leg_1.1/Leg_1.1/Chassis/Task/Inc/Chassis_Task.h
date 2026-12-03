#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include "main.h"

#include "Check_Task.h"
#include "Can_Feedback.h"
#include "PID.h"
#include "Ins_Task.h"
#include "math.h"
#include "VMC.h"
#include "LQR.h"
#include "wheel_kalman.h"

#define RC_X_S          660.0f
#define RC_W_S        66000.0f
#define RC_DEADBAND     5

//轮子半径
#define R    0.06f

//东莞减速箱的转矩常数(Nm/A)
#define Kt   0.2462823725981621f

#define ABS(x)		      ((x>0)? (x): (-x)) 

typedef struct
{	
	float phi0;
	float phi1;
	float phi2;
	float phi3;
	float phi4;
	
	float d_phi0;
	float d_phi1;
	float d_phi4;
	
	float d_L0;
	
	//轮毅电机输出扭矩
	float T_Wheel;
	//轮毅电机输出电流
	float A;
	//关节电机输出扭矩(逆时针为正)
	float T_A;
	float T_E;
	
	//腿长
	float L0;
	float Target_L0;

	//支持力
	float F0;
	float Inverse_F0;
	//扭矩力
	float Tp;
	float Inverse_Tp;
	
	//腿部摆杆的角度以及角加速度(顺时针为正)
	float theta;
	float d_theta;
	
	//对腿部摆杆的压力
	float F_N;
}
Leg_Current_Situation_t;

typedef struct
{
	//机体的YAW(逆时针为正)
	float yaw;     
	float d_yaw;
	
	//机体摆杆的角度以及角加速度(顺时针为正)
  float theta;
	float d_theta;
	
	//机体向前位移以及速度(向前为正)
	float x;
	float d_x;
	
	//二轮模型(x向前为正 w逆时针为正)
	float x_speed_t;
	float yaw_t;
	
	float Yaw_Target;
	float Yaw_Speed_Target;
}
Body_Current_Situation_t;

void Chassis_Init(void);
void Chassis_Task(void);

void Save_Zero(void);

void Variable_Information_Acquisition(void);

void Leg_Long_Control(void);

void Vmc(void);

void LQR(void);

void Chassis_Control(void);
void Chassis_Can_Data_Send(void);

float Whole_Circle_Angle(float num);
float Half_Circle_Angle(float num);
float Half_Circle_RADIAN(float num);
float Max_Output(float num,float max);
int16_t Limit_Min(int16_t num,int min);
float Find_Min_Angle(float measure, float ref);
float Find_Min_RADIAN(float measure, float ref);

extern float wheel_speed;
extern Leg_Current_Situation_t Leg[2];
extern Body_Current_Situation_t Body;

#endif
