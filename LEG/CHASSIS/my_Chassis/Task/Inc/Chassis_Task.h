#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include "Ins_Task.h"
#include "main.h"
#include "Check_Task.h"
#include "VMC.h"
#include "DaMiao_Motor.h"
#include "Dji_Motor.h"
#include "wheel_kalman.h"

#include "PID.h"
#include "LQR.h"

#include "bsp_dwt.h"

//轮半径与周长
#define WHEEL_RADIUS     0.06f
#define WHEEL_CIRCUMFERENCE 2*WHEEL_RADIUS*PI
   
//遥控器控制死区（防误触）	 
#define RC_DEADBAND     10.0f
//遥控器控制值的范围（-660~+660）
#define RC_X  440

#define RC_S  660


#define RC_Yaw  66000.0f


extern PID_t L_L_Pid;
extern PID_t L_R_Pid;

//重置零点状态机
typedef enum
{
  ZERO_STATE_RETRACT = 0, // 收腿
  ZERO_STATE_SAVE,        // 保存零点
  ZERO_STATE_RELEASE,     // 停力退出
  ZERO_STATE_DONE         // 完成（退出循环）	
}Save_Zero_t;

extern Save_Zero_t S_Z;

//底盘的数据
typedef struct ChassisStatus 
{
	float RC_V_x_t;
	float RC_Yaw_t;
	float RC_d_Yaw_t;
	
	float Yaw; //
	float d_Yaw;
	float Yaw_t;
	float d_Yaw_t;
	
	float Pitch; //
	float d_Pitch;
	float Pitch_t;
	float d_Pitch_t;

	//车体前进的位移,目标位移与速度
	float x;
	float d_x;
	float x_t; 
	float d_x_t;
	
	float L_L_phi0_t;
	float L_R_phi0_t;
	
	
	float DM8009_1_Out;
	float DM8009_2_Out;
	float DM8009_3_Out;
	float DM8009_4_Out;

	float Dji3508_L_Out;
	float Dji3508_R_Out;
	
}Chassis_Status_t;

extern Chassis_Status_t C_S;

//关节电机的角度和角速度
typedef struct Joint
{

	//实际角度
	float phi1,phi2,phi3,phi4;
	float d_phi1,d_phi2,d_phi3,d_phi4;
	
	//逆解算出的角度
	float Inverse_phi1,Inverse_phi4;
	
}Joint_t; //各个关节的角度和角速度（弧度制）

extern Joint_t J_L;
extern Joint_t J_R;

//实际并腿中各点的坐标
typedef struct ActualLeg
{
	float B_X;
	float B_Y;
	
	float d_B_X;
	float d_B_Y;

	float D_X;
	float D_Y;
	
	float d_D_X;
	float d_D_Y;

	float C_X;
	float C_Y;
	
	float d_C_X;
	float d_C_Y;

	//关节电机输出扭矩(逆时针为正)
	float T_A;
	float T_E;

	
}Actual_Leg_t; //腿上的各个坐标

extern Actual_Leg_t A_L_L;
extern Actual_Leg_t A_L_R;

//在解算中虚拟腿的各个数据
typedef struct VirtualLeg
{	
	float F0; //虚拟腿的轴向力 (负责腿长变化的力矩)
	float Tp; //虚拟腿末端的偏摆力矩 （负责车体平衡的力矩）
	
	float Inverse_F0; //逆解得到的
	float Inverse_Tp;
	
	float L0;         //虚拟腿长
	float Target_L0;  //目标虚拟腿长
	float d_L0;         //虚拟腿长

	
	float phi0;   
	float d_phi0;   
	
	float theta; //虚拟腿与竖直方向上的夹角
	float d_theta; //虚拟腿与竖直方向上的夹角
	
	float phi0_t;      
	float d_phi0_t;    	
	
	float F_N;
	
}Virtual_Leg_t;

extern Virtual_Leg_t V_L_L;
extern Virtual_Leg_t V_L_R;

//轮毂电机的各个值
typedef struct 
{
	double Speed;
	double Delta_Angle;
	double Displacement;	
	
}Wheel_Status_t;

extern Wheel_Status_t W_S_L;
extern Wheel_Status_t W_S_R;

void Chassis_Task(void);
void Chassis_Init(void);
void Chassis_Follow(void); 
void Chassis_Control(void);
void Chassis_Controller(void);
void Chassis_Data_Send(void);

void Chassis_Get_Target(void);
void Joint_To_Leg(void);

void Leg_Controller(void);
void Save_Zero(void);
void VMC_Control(void);
void Leg_Get_Target(void);

void Get_Chassis_Data(void);
void Body_X_Speed_Convergence(float *d_x);
void Body_X_Convergence(void);
void Body_Yaw_Convergence(void);

extern PID_t Roll_Pid;
extern PID_t Splits_Pid;

extern float locked_yaw_target; // 锁存的目标角度值
extern uint8_t locked_x;


/*

//	W_S_L.Displacement = W_S_L.Delta_Angle / 360.0f * WHEEL_CIRCUMFERENCE;
//	W_S_R.Displacement = W_S_R.Delta_Angle / 360.0f * WHEEL_CIRCUMFERENCE ;
//	C_S.x = (W_S_R.Displacement - W_S_L.Displacement) / 2.0f;

*/


/*

所谓底盘控制，无非分为这几步

1. 通过遥控器，给车体赋一个物理意义上的值，比如车往前开几m/s

2. 将这个物理意义上的值通过运动学解算，得到电机需要转动的角度和速度

3. 通过控制算法，把电机需要转动的角度和速度转换成电机需要的控制电流

4. 通过Can通信，将控制电流发给电机

*/

/*
	
	关节电机控制
	
	1.读取关节电机的值 
	
	2.通过关节电机的值推出实际腿的各个夹角和各个坐标
	
	3.通过这些坐标算出虚拟腿的极坐标（L0,phi0）
	
	4.结合虚拟腿和实际腿的参数来算出雅可比矩阵
	
	5.通过对雅可比矩阵进行矩阵变换得到合适的矩阵
	
	6.将矩阵与F0和Tp相乘，得到关节电机需要的值 

	//F0 : 虚拟腿的轴向力（由控制腿长的PID输出的值）
	//Tp : 虚拟腿末端的偏转角力矩 （由LQR输出，主要用于控制车体平衡）
	
*/

/*
	几个额外的PID，其实主要都是为了保持转向时的平衡
	
	1.最基础的转向，PD控制	
	
*/

/*
	调节输出限幅

	由于雅可比元素的最大绝对值是 0.11（米）（测试的大概值）
	这意味着当轴向力 F0=1N 时，通过 VMC 映射到关节上的力矩最大约为 0.11 N·m。
	8009的额定扭矩是 20 N·m。
	反推出最大轴向力 20 / 0.11 = 180N
	留%20给Tp和动态过冲，180*0.8 = 144
*/



//	W_S_R.Speed = Dji_3508[0].speed_rpm / DongGuan_GearBox / 60.0f * WHEEL_CIRCUMFERENCE; 	
	//RPM              /* 电机的转速 */
	//RPM						   /*       输出轴的转速        */
	//RPS				       /*				        转换成每秒           */
	//m/s						   /*				            转换成线速度                  */


//	W_S_L.Delta_Angle = Dji_3508[1].Sum_Delta_Angle / DongGuan_GearBox ;
//	W_S_R.Delta_Angle = Dji_3508[0].Sum_Delta_Angle / DongGuan_GearBox ;




#endif
