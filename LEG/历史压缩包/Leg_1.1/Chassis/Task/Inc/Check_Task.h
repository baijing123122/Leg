#ifndef __CHECK_TASK_H
#define __CHECK_TASK_H

#include "main.h"

#include "Can_Feedback.h"
#include "bsp_buzzer.h"
#include "Can_Feedback.h"
#include "VMC.h"

//整车控制状态
typedef enum
{
	STOP,
	RC,
	MOUSE
}Controlled_State_t;

typedef struct 
{
  float LastP;            //上次估算协方差 初始化值为0.02		--e(ESTk-1)  上次协方差
  float Now_P;            //当前估算协方差 初始化值为0		--预测e(ESTk)	当前估算协方差
  float out;              //卡尔曼滤波器输出 初始化值为0
  float Kg;               //卡尔曼增益 初始化值为0				--Kk
  float Q_k;              //过程噪声协方差 初始化值为0.001
	float R_k;              //观测噪声协方差 初始化值为0.543		--e(MEAk)  测量误差
}KFP;

void Check_Init(void);
void Check_Task(void);

void Ready_Buzzer(void);

void Ground_Detection(void);

float kalmanFilter(KFP *kfp,float input);

extern Controlled_State_t Controlled_State;
extern int Ready_Buzzer_Flag;
extern float Inverse_FN[2];;

#endif
