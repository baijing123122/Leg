#include "Vofa.h"

void Float_to_Byte(float f,unsigned char byte[])
{
    FloatLongType fl;
    fl.fdata=f;
    byte[0]=(unsigned char)fl.ldata;
    byte[1]=(unsigned char)(fl.ldata>>8);
    byte[2]=(unsigned char)(fl.ldata>>16);
    byte[3]=(unsigned char)(fl.ldata>>24);
}



void JustFloat_Test(UART_HandleTypeDef *huart)	
{
	float ch[13];
	ch[0] = Chassis_Status.V_W_Target;
	ch[1] = Chassis_Status.Min_Angle;
	
	ch[2] = Chassis_Status.current_x;
	ch[3] =	Chassis_Status.current_v;
	ch[4] = Chassis_Status.current_theta[0];
	
	ch[5] = current[0];
	ch[6] = current[1];
	
	ch[7] = Chassis_Status.L_Motor_Out;
	ch[8] = Chassis_Status.R_Motor_Out;
	
	ch[9] = turn_torque;
	
	uint8_t byte[4]={0};		
	uint8_t tail[4]={0x00, 0x00, 0x80, 0x7f};
	
	for (uint8_t i = 0; i < 10 ;i++)
	{
		Float_to_Byte(ch[i],byte);
		HAL_UART_Transmit(huart,byte,4,50);	
	}
		
	HAL_UART_Transmit(huart,tail,4,50);
}





