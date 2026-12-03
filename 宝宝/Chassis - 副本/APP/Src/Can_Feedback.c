#include "Can_Feedback.h"



/*******************************************************************************************************
接收CAN总线上的反馈值并处理
********************************************************************************************************/

uint16_t Yaw_ecd,Yaw_Angle;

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
		//遥控器数据
		case 0x111:
		{
			Rc_Ctrl.rc.ch[0] = (int16_t)(Rx_Data1[0] << 8 | Rx_Data1[1]);
			Rc_Ctrl.rc.ch[1] = (int16_t)(Rx_Data1[2] << 8 | Rx_Data1[3]);
			Rc_Ctrl.rc.ch[4] = (int16_t)(Rx_Data1[4] << 8 | Rx_Data1[5]);
			Rc_Ctrl.rc.s[0] = Rx_Data1[6];
			Rc_Ctrl.rc.s[1] = Rx_Data1[7];
			break;
		}
		
		//
		case 0x112:
		{
			Yaw_ecd = (Rx_Data1[2] << 8 | Rx_Data1[3]);
			Yaw_Angle = Yaw_ecd / 8192.0f * 360.0f;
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
	
	if(RxState!=HAL_OK)  return;
	
	switch(CAN2_RxHeader.StdId)
	{
		//底盘电机
		case 0x141:
		{
			Receive_MF_Motor_Data(&LK_measure_L,Rx_Data2);
			Process_Motor_Data(&LK_measure_L , 0);
			Motor_To_Wheel(&LK_measure_L ,&wheel_status_L);
			break;
		}
		case 0x142:
		{
			Receive_MF_Motor_Data(&LK_measure_R,Rx_Data2);
			Process_Motor_Data(&LK_measure_R , 1);
			Motor_To_Wheel(&LK_measure_R ,&wheel_status_R);

			break;
		}
		
		default:
		{
			break;
		}
	}
}
