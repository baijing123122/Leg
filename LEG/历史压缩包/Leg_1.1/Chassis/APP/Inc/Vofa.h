#ifndef __VOFA_H
#define __VOFA_H

#include "main.h"

#include "usbd_cdc_if.h"
#include "Ins_Task.h"
#include "Chassis_Task.h"

typedef union
{
	float v_f;
	uint8_t v_u8[4];
}TypedefVofa;

void Vofa_Init(void);
void Vofa_Send_Message(void);

#endif


