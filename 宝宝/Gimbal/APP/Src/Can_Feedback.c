#include "Can_Feedback.h"

//电机结构体
motor_fbpara_t Dm4310_Yaw_Motor;
motor_measure_t Dji6020_Pitch_Motor;
motor_measure_t Dji6020_Yaw_Motor;
motor_measure_t M3508[2];
motor_measure_t M2006;

/*******************************************************************************************************
接收CAN总线上的反馈值并处理
********************************************************************************************************/

CAN_RxHeaderTypeDef CAN1_RxHeader;
uint8_t Rx_Data1[8];

CAN_RxHeaderTypeDef CAN2_RxHeader;
uint8_t Rx_Data2[8];

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	HAL_StatusTypeDef RxState;
	RxState = HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO0,&CAN1_RxHeader,Rx_Data1);
	
	while(RxState!=HAL_OK){;}
		
	switch(CAN1_RxHeader.StdId)
	{
		case 0x201:
		{
			Get_Motor_Measure(&M2006,Rx_Data1);
			break;
		}
		case 0x205:
		{
			Get_Motor_Measure(&Dji6020_Yaw_Motor,Rx_Data1);
			break;
		}

		case 0x206:
		{
			Get_Motor_Measure(&Dji6020_Pitch_Motor,Rx_Data1);
			break;
		}
		default:
		{
			break;
		}
	}
}


void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	HAL_StatusTypeDef RxState;
	RxState=HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO1,&CAN2_RxHeader,Rx_Data2);
	
	while(RxState!=HAL_OK){;}
		
	switch(CAN2_RxHeader.StdId)
	{   
		case 0x202:
		{
			Get_Motor_Measure(&M3508[0],Rx_Data2);
			break;
		}
		case 0x203:
		{			
			Get_Motor_Measure(&M3508[1],Rx_Data2);
			break;
		}
		default:
		{
			break;
		}
	}
}
