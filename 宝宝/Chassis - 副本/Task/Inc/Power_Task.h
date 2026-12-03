#ifndef __POWER_TASK_H
#define __POWER_TASK_H

#include "main.h"

#include "stdint.h" 
#include "Chassis_Task.h"
#include "Referee.h"
#include "PID.h"
#include "Check_Task.h"

#define TorqueCoefficient 				1.99688994e-6f    //(20/16384)*(0.3)*(187/3591)/9.55
															

#define K2_T							1.7699e-07f				//1.453e-07f				//0.3*(187/3591)*(20/16384) * 0.3*(187/3591)*(20/16384)*k2
#define K1   							1.23e-07f
#define Constant 				 		4.081f						//静态电流值（电调消耗功率）
#define MaxP							60

typedef struct
{
	float Torque_Current_Coefficient; //力矩电流系数
	float k1;
	float k2_t;
	float Static_Current;  //静态电流值
	
	float Original_Power[4];  //单轮原始功率
	float Total_Power;
	float Max_Power;
	float End_Power[4];
	float End_Total_Power;
	float Scaling_Factor;
	float Scaled_Down_Power[4];   //缩放后的功率
	float Quadratic_Formula[4];   //求根公式
	float QF_A;                //求根系数A,B,C
	float QF_B[4];
	float QF_C[4];
	float x1[4];									//求解出的根x1,x2
	float x2[4];
	
	float MotorOut[4];
	
	float A_Motor_Out;
	float B_Motor_Out;
	float C_Motor_Out;
	float D_Motor_Out;
	
	float Buffer_Energy;
	float Input_Power;
}power_status_t;

extern power_status_t Power_Status;

void Power_Init(void);
void Power_Task(void);

void Power_Control(void);

typedef enum
{
	Robot_Chassis_Type_HP,
	Robot_Chassis_Type_Power
}Robot_Chassis_Type_t;

extern Robot_Chassis_Type_t Robot_Chassis_Type;




#endif

/*
	电机的损耗（如铜损）与实际电流的平方成正比

	为什么要使用转矩电流值？
	因为转矩电流值是A，这是一个真实的电流值，而功率控制里面的公式是基于现实的，所以必须进行转换
	
	current value -> -16384 ~ 0 ~ 16384 (电流值)（我们发给电调的控制电流值）
	torque current -> -20A ~ 0 ~ 20A (力矩电流)（电调发给电机的转矩电流值）
	力矩电流 = 20 / 16384 * （电流值）
	转子力矩 = 0.3N*m/A * （187 / 3591 ）（减速比）* 力矩电流 
			   转矩常数                 
					
	转子功率 = 转子力矩 * 转子转速（RPM） * 60 / 2*PI
			   
	Power = k0 + k1 * I + k2 * w + k3 * I * w + k4 * I^2 + k5 * w^2 
	
	总功率 =  k1 * I + k2 * w +K3*转子功率 + K4 * Omega的平方 + K5 * 转子力矩的平方 + 静态电流常数（K0）
*/

