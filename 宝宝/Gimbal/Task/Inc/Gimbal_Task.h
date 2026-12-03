#ifndef __GIMBAL_TASK_H
#define __GIMBAL_TASK_H

#include "main.h"
#include "Ins_Task.h"
#include "PID.h"
#include "Remote_Control.h"
#include "Check_Task.h"

#define RC_DEADBAND                 5
#define RC_PITCH_SENSITIVITY        0.001
#define RC_YAW_SENSITIVITY          0.001

#define MOUSE_PITCH_SENSITIVITY     0.005
#define MOUSE_YAW_SENSITIVITY       0.0001

#define PITCH_UP_LIMIT_POSITION     28
#define PITCH_DOWN_LIMIT_POSITION   -11

typedef struct 
{
	const float * Pitch_Position;
	const float * Pitch_Omega;
	const float * Yaw_Position;
	const float * Yaw_Omega;
	
	int16_t Rc_Pitch;
	int16_t Rc_Yaw;
	
	float Pitch_Motor_Out;
	float Yaw_Motor_Out;
	
	float Pitch_Target;
	float Yaw_Target;
	
}Gimbal_Status_t;

extern Gimbal_Status_t Gimbal_Status;
extern PID_t Yaw_P_Pid;
extern PID_t Yaw_S_Pid;
extern PID_t Pitch_P_Pid;

int16_t Limit_Min(int16_t num,int min);

void Gimbal_Task(void);

void Gimbal_Init(void);
void Gimbal_Get_Target(void);
void Gimbal_Control(void);
void Gimbal_Target_Limit(void);
void Gimbal_Controller(void);
void Gimbal_Can_Data_Send(void);

#endif
