#ifndef __DJI_MOTOR_H
#define __DJI_MOTOR_H

#include "main.h"

#include "bsp_can.h"

typedef struct
{
	uint16_t ecd;
	int16_t speed_rpm;//bz:Ë³Ê±ÕëÎªÕý
	int16_t given_current;
	uint8_t temperate;
	int16_t last_ecd;
} motor_measure_t;

void Get_Motor_Measure(motor_measure_t *motor_measure, uint8_t *rx_data);

void Dji_Motor_Ctrl(CAN_HandleTypeDef* hcan,int16_t one,int16_t two,int16_t tree,int16_t four);

#endif
