#ifndef __CHECK_TASK_H
#define __CHECK_TASK_H

#include "main.h"

#include "Remote_Control.h"
#include "Damiao_Motor.h"
#include "Can_Feedback.h"
#include "bsp_buzzer.h"
#include <stdbool.h>


typedef enum
{
	Enable=1,
	Disable=0
}AUTO_AIM;

extern AUTO_AIM auto_aim;


//Õû³µ¿ØÖÆ×´Ì¬
typedef enum
{
	STOP,
	RC,
	MOUSE
}Control_State_t;

extern Control_State_t Control_State;

typedef enum
{
	Stop,
	Prepare,
	Fire,
	SingleFire
}Boost_Mode_t;

extern Boost_Mode_t Boost_Mode;

typedef enum
{
	SingleFire_Flag,
	BurstFire_Flag
}Boost_Flag_t;

extern Boost_Flag_t Boost_Flag;


typedef struct 
{
	bool F;
	bool Q;
	bool Mouse_L;
	bool Mouse_R;
	 
	bool F_Time;
	bool Q_Time;
	bool Mouse_L_Time;
	bool Mouse_R_Time;

}Mouse_Flag_t;

extern Mouse_Flag_t Mouse_Flag;

void Check_Init(void);
void Check_Task(void);
void Ready_Buzzer(void);

void Boost_RC_Mode(void);
void Boost_Mouse_Mode(void);
uint8_t GetKeyState(uint16_t keyMask);

extern int Ready_Buzzer_Flag;

void Clear(void);
void Push(float __Data , float *Queue);
float Pop(float *Queue);



#endif
