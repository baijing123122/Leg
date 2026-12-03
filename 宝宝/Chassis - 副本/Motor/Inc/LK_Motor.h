#ifndef __LK_MOTOR_H
#define __LK_MOTOR_H

#include "main.h"

#include "bsp_can.h"


#define LK_Reduction_Ratio 1.0f //MS9025   

#define Torque_Constant 0.32f //N.m/A 

#define REAL_TO_CONTROL 2048.0f/16.5f 

typedef struct
{
	int16_t order;
	int8_t temperature;
	int16_t iq;
	int16_t speed;
	uint16_t encoder; //0~65535
	uint16_t offset;
	
	float Angle;
	float Last_Angle;
	float delta;
	

	
}LK_measure_t;

extern LK_measure_t LK_measure_L;
extern LK_measure_t LK_measure_R;


void LK_Motor_ON(CAN_HandleTypeDef* hcan,uint32_t id);
void LK_Motor_STOP(CAN_HandleTypeDef* hcan,uint32_t id);
void MS_Motor_Control(CAN_HandleTypeDef* hcan ,int16_t id,int16_t one,int16_t two,int16_t three,int16_t four );
void Receive_MF_Motor_Data(LK_measure_t *LK_measure , uint8_t *rx_data);
void LK_Motor_OFF(CAN_HandleTypeDef* hcan,uint32_t id);
void Process_Motor_Data(LK_measure_t *LK_measure , uint8_t motor_num);



#endif
