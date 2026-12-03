#ifndef __DJI_MOTOR_H
#define __DJI_MOTOR_H

#include "main.h"

#include "bsp_can.h"
#include "Tool.h"

//这里藏了一个坑，如果写成DongGuan_GearBox 268.0f/17.0f ,虽然在数学上是一样的，但就是不行
//唉，我的C语言还是太差了
#define DongGuan_GearBox 15.7647057f

//3508
//控制电流 -16384~0~16384 ，电调输出的转矩电流 -20~0~20A。
//东莞减速箱的转矩常数(Nm/A)
#define DG_Torque_Constant 0.2462823725981621f
#define REAL_TO_CONTROL 819.2f  // *16384 / 20 



typedef struct
{
	uint16_t ecd;
	int16_t speed_rpm;
	int16_t given_current;
	uint8_t temperate;
	
	uint16_t offset;	
	float Angle;
	float Last_Angle;
	float Delta_Angle;
	float Sum_Delta_Angle;
	
}motor_measure_t;

extern motor_measure_t Dji_3508[2];

void Get_Motor_Measure(motor_measure_t *motor_measure, uint8_t *rx_data);

void Dji_Motor_Ctrl(CAN_HandleTypeDef* hcan,int16_t one,int16_t two,int16_t three,int16_t four);

void Process_Motor_Data(motor_measure_t *Dji3508 , uint8_t motor_num ,uint16_t T);

#endif
