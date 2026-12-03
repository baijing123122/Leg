#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include "main.h"

#include "Check_Task.h"
#include "Ins_Task.h"
#include "LK_Motor.h"
#include "LQR.h"
#include "PID.h"


#define WHEEL_RADIUS    0.1f
#define WHEEL_CIRCUMFERENCE 2*WHEEL_RADIUS*PI
              
#define RC_DEADBAND     5
#define RC_S  660

#define Yaw_Zero 7590.0f / 8192.0f * 360.0f

typedef struct 
{
	const float   * current_theta;
	const float	  * current_omega_Pitch;
	const float	  * current_omega_Yaw;
		
	float current_x;
	float current_v;

	float Target_V_X;
	float Target_X;
	
	float L_Motor_Out;
	float R_Motor_Out;
	
	float V_W;
	float V_W_Target;
	float Follow_Theta;
	float Min_Angle;

	
}chassis_status_t;

extern chassis_status_t Chassis_Status;

typedef struct 
{

	double Delta_Angle;
	double Displacement;
	double Speed;
	
}wheel_status_t;

extern wheel_status_t wheel_status_L;
extern wheel_status_t wheel_status_R;
extern float turn_torque;

void Chassis_Task(void);
void Chassis_Init(void);
void Chassis_Follow(void);
void Chassis_Control(void);
void Chassis_Controller(void);
void Chassis_Can_Data_Send(void);
void Motor_To_Wheel(LK_measure_t *LK_measure ,wheel_status_t *wheel_status);
void LQR_Caluate(wheel_status_t *wheel_status_L,wheel_status_t *wheel_status_R ,chassis_status_t *Chassis_Status);


#endif
