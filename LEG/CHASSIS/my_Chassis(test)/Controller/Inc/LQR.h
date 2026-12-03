#ifndef __LQR_H
#define __LQR_H

#include "main.h"

#include "Chassis_Task.h"
#include "Dji_Motor.h"

#define Theta_L_MAX 0.20f
#define Theta_R_MAX 0.20f
#define Theta_B_MAX 0.10f


typedef enum
{
	STATIC,
	CHANGE
}LEG_CONTROL_t;

extern LEG_CONTROL_t LEG_CONTROL;


struct ChassisStatus;
struct VirtualLeg;

void Original_To_Real_K(float L_l,float L_r);

void LQR_Set_Target(float x, float v, float Yaw, float d_Yaw,float L_theta, float L_d_theta, float R_theta, float R_d_theta, float Pitch, float d_Pitch);
		
void LQR_Caluate(struct ChassisStatus *C_S, struct VirtualLeg *V_L, struct VirtualLeg *V_R ,LEG_CONTROL_t LEG_CONTROL);

extern float torque[4]; // 输出力矩 [左轮, 右轮]

extern float current[4];// 控制电流 [左轮, 右轮]

extern float error[10];  // 状态误差向量

extern float setpoint[10];  // 期望状态 [x, v, theta, omega]

#endif
