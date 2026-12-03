#include "LK_Motor.h"

/* 
	LK电机
	MS9025 ( MF系列 )
	MS4005 ( MS系列 )
*/

LK_measure_t LK_measure_L;
LK_measure_t LK_measure_R;

void LK_Motor_ON(CAN_HandleTypeDef* hcan,uint32_t id)
{
	uint8_t Data[8];

	Data[0] = 0x88;
	Data[1] = 0x00;
	Data[2] = 0x00;
	Data[3] = 0x00;
	Data[4] = 0x00;
	Data[5] = 0x00;
	Data[6] = 0x00;
	Data[7] = 0x00;
	
	
	Can_TxMessage(hcan,id,8,Data,0);

}

void LK_Motor_OFF(CAN_HandleTypeDef* hcan,uint32_t id)
{
	uint8_t Data[8];
	
	Data[0] = 0x80;
	Data[1] = 0x00;
	Data[2] = 0x00;
	Data[3] = 0x00;
	Data[4] = 0x00;
	Data[5] = 0x00;
	Data[6] = 0x00;
	Data[7] = 0x00;
	
	Can_TxMessage(hcan,id,8,Data,0);

}

void LK_Motor_STOP(CAN_HandleTypeDef* hcan,uint32_t id)
{
	uint8_t Data[8];
	
	Data[0] = 0x81;
	Data[1] = 0x00;
	Data[2] = 0x00;
	Data[3] = 0x00;
	Data[4] = 0x00;
	Data[5] = 0x00;
	Data[6] = 0x00;
	Data[7] = 0x00;
	
	Can_TxMessage(hcan,id,8,Data,0);

}

void MS_Motor_Control(CAN_HandleTypeDef* hcan ,int16_t id,int16_t one,int16_t two,int16_t three,int16_t four )
{
	uint8_t Data[8];
		
	Data[0] = one ;
	Data[1] = one >> 8;
	Data[2] = two ;
	Data[3] = two >> 8;
	Data[4] = three ;
	Data[5] = three >> 8;
	Data[6] = four ;
	Data[7] = four >> 8; //与3508正好相反
	Can_TxMessage(hcan,id,8,Data,0);

}

//current数据范围是-2048~2048
//对应MF电机的实际转矩电流范围是-16.5A~16.5A
void Receive_MF_Motor_Data(LK_measure_t *LK_measure , uint8_t *rx_data)
{	
		
	LK_measure->order = rx_data[0];
	LK_measure->temperature = rx_data[1];
	LK_measure->iq = (int16_t)(rx_data[3] << 8 | rx_data[2]);
	LK_measure->speed = (int16_t)(rx_data[5] << 8 | rx_data[4]);   //度/秒
	LK_measure->encoder = (uint16_t)(rx_data[7] << 8 | rx_data[6]);
	
}
uint8_t Motor_Flag[8] = {0};

void Process_Motor_Data(LK_measure_t *LK_measure , uint8_t motor_num)
{	
	if (!Motor_Flag[motor_num])
	{
		LK_measure->offset = LK_measure->encoder; //记录初始位置
		LK_measure->Angle = (LK_measure->encoder - LK_measure->offset) / 65535.0f * 360.0f;
		LK_measure->Last_Angle = LK_measure->Angle;
		LK_measure->delta = 0;
		Motor_Flag[motor_num] = 1;
	}

	LK_measure->Angle = (LK_measure->encoder - LK_measure->offset) / 65535.0f * 360.0f;
	
	LK_measure->delta = LK_measure->Angle - LK_measure->Last_Angle; //与上一时刻角度的角度差
	
	if(LK_measure->delta > 180)       // 正向溢出（实际是负向旋转）
        LK_measure->delta -= 360;
    else if(LK_measure->delta < -180) // 负向溢出（实际是正向旋转）
        LK_measure->delta += 360;

	LK_measure->Last_Angle = LK_measure->Angle; //更新
	
}


