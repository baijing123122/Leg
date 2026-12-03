#include "Dji_Motor.h"

motor_measure_t Dji_3508[2];

/*******************************************************************************************************
获取DJI电机传回的数值
********************************************************************************************************/
void Get_Motor_Measure(motor_measure_t *motor_measure, uint8_t *rx_data)                                    
{                                                                   
	motor_measure->ecd           = (uint16_t)(rx_data[0] << 8 | rx_data[1]);            
	motor_measure->speed_rpm     = (uint16_t)(rx_data[2] << 8 | rx_data[3]);      
	motor_measure->given_current = (uint16_t)(rx_data[4] << 8 | rx_data[5]);  
	motor_measure->temperate     = rx_data[6];                                   
}

void Dji_Motor_Ctrl(CAN_HandleTypeDef* hcan,int16_t one,int16_t two,int16_t three,int16_t four)
{
	uint8_t data[8];
	
	uint32_t id = 0x200;
	
	data[0] = one >> 8;
	data[1] = one;
	data[2] = two >> 8;
	data[3] = two;
	data[4] = three >> 8;
	data[5] = three;
	data[6] = four >> 8;
	data[7] = four;
	
	Can_TxMessage(hcan,id,8,data,0);
}

uint8_t Motor_Flag[8] = {0};
void Process_Motor_Data(motor_measure_t *Dji3508 , uint8_t motor_num ,uint16_t T)
{	
	float  err1, err2;
	
	if (!Motor_Flag[motor_num])
	{
		Dji3508->offset = Dji3508->ecd; //记录初始位置
		Dji3508->Angle = (Dji3508->ecd - Dji3508->offset) / 8192.0f * 360.0f;
		Dji3508->Last_Angle = Dji3508->Angle;
		Dji3508->Delta_Angle = 0;
		Motor_Flag[motor_num] = 1;
	}

	Dji3508->Angle = (Dji3508->ecd - Dji3508->offset) / 8192.0f * 360.0f;
	
	Dji3508->Delta_Angle = Dji3508->Angle - Dji3508->Last_Angle; //与上一时刻角度的角度差
	
	if (Dji3508->Delta_Angle > 0)
	{
		err1 = Dji3508->Delta_Angle - T;
		err2 = Dji3508->Delta_Angle;
	}
	
	else
	{
		err1=Dji3508->Delta_Angle+T; //正转，自加一个周期的角度值（360）
		err2=Dji3508->Delta_Angle;
	}
	
	if(ABS(err1)<ABS(err2)) //不管正反转，肯定是转的角度小的那个是真的
	{
		Dji3508->Delta_Angle = err1;
	}
	else
	{
		Dji3508->Delta_Angle = err2;
	}

	Dji3508->Sum_Delta_Angle += Dji3508->Delta_Angle;
	
	Dji3508->Last_Angle = Dji3508->Angle; //更新
	
}
