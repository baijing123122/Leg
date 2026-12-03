#include "Board_Can_Task.h"

void Board_Can_Task(void)
{
	Send_Referee();
}	

void Send_Referee(void)
{
	uint8_t Data[8];
	
//	Data[0] = Robot_Status.shooter_barrel_heat_limit >> 8;
//	Data[1] = Robot_Status.shooter_barrel_heat_limit;
//	Data[2] = Robot_Status.shooter_barrel_cooling_value >> 8;
//	Data[3] = Robot_Status.shooter_barrel_cooling_value;
//	Data[4] = Power_Heat_Data.shooter_17mm_1_barrel_heat >> 8;
//	Data[5] = Power_Heat_Data.shooter_17mm_1_barrel_heat;
//	Data[6] = Robot_Status.robot_id;
//	Data[7] = Robot_Status.power_management_gimbal_output;
	
	Can_TxMessage(&hcan1,0x111,0x08,Data,0);
}

