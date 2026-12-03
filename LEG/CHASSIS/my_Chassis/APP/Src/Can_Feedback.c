#include "Can_Feedback.h"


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
		case 0x10:
		{
			Receive_Motor_Data(&DM_8009[0],Rx_Data1,DM8009);
			break;
		}
		case 0x20:
		{
			Receive_Motor_Data(&DM_8009[1],Rx_Data1,DM8009);
			break;
		}
		case 0x201:
		{
			Get_Motor_Measure(&Dji_3508[0],Rx_Data1);
//			Process_Motor_Data(&Dji_3508[0],0,360);
			break;
		}
		case 0x203:
		{
			Get_Motor_Measure(&Dji_3508[1],Rx_Data1);
//			Process_Motor_Data(&Dji_3508[1],1,360);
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
		case 0x30:
		{
			Receive_Motor_Data(&DM_8009[2],Rx_Data2,DM8009);
			break;
		}
		case 0x40:
		{
			Receive_Motor_Data(&DM_8009[3],Rx_Data2,DM8009);
			break;
		}
		default:
		{
			break;
		}
	}
}
