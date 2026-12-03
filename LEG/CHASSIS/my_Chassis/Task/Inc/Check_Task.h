#ifndef __CHECK_TASK_H
#define __CHECK_TASK_H

#include "main.h"

#include "Remote_Control.h"
#include "Chassis_Task.h"
#include "Can_Feedback.h"
#include "bsp_buzzer.h"
#include <stdbool.h>
#include "Referee_Task.h"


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
	Forward,
	Non_Forward,
	Follow,
	Gyro
}Chassis_Mode_t;

extern Chassis_Mode_t C_M;

typedef enum
{
	LOW,
	MIDDLE,
	HIGH
}Leg_Mode_t;

extern Leg_Mode_t L_M;

typedef struct 
{
	uint8_t E;
	uint8_t Shift;
	uint8_t Fast;
	uint8_t V;
	uint8_t Key_Z;
	uint8_t Cap_State;

	
	uint32_t E_Time;
	uint32_t Shift_Time;
	uint32_t V_Time;
	uint32_t Z_Time_1;
	uint32_t Z_Time_2;

}Mouse_Flag_t;

extern Mouse_Flag_t Mouse_Flag;

void Check_Init(void);
void Check_Task(void);
void Ready_Buzzer(void);

extern int Ready_Buzzer_Flag;

uint8_t GetKeyState(uint16_t keyMask);
void Chassis_RC_Mode(void);
void Chassis_Mouse_Mode(void);
extern bool RestUIflag;

void Leg_RC_Mode(void);



#endif
