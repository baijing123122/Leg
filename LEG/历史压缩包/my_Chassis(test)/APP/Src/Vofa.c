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
	float ch[10];
	
	uint8_t byte[4]={0};		
	uint8_t tail[4]={0x00, 0x00, 0x80, 0x7f};
	
//	ch[0] = error[0]; //车身水平位移
//	ch[1] = error[1]; //车身水平速度
//	ch[2] = error[2]; //Yaw
//	ch[3] = error[3]; //d_Yaw
	ch[4] = error[4]; //左腿倾斜角
	ch[5] = error[5]; //左腿倾斜角速度
	ch[6] = error[6]; //右腿倾斜角
	ch[7] = error[7]; //右腿倾斜角速度
	ch[8] = error[8]; //Pitch
 	ch[9] = error[9]; //d_Pitch
//	ch[10] = 0;
//	
//	ch[0] = C_S.x;
//	
//	ch[1] = C_S.d_x;
//	ch[2] = C_S.d_x_t;
	
//	ch[0] = setpoint[2];
//	ch[1] = C_S.Yaw;

//	ch[3] = setpoint[3];
//	ch[4] = C_S.d_Yaw;
	
//	ch[4] = setpoint[2];
//	ch[5] = C_S.Yaw;

//	ch[0] = error[1];
	
//	ch[0] = C_S.DM8009_1_Out;
//	ch[1] = C_S.DM8009_2_Out;
//	ch[2] = C_S.DM8009_3_Out;
//	ch[3] = C_S.DM8009_4_Out;

//	ch[4] = C_S.Dji3508_L_Out;
//	ch[5] = C_S.Dji3508_R_Out;

//	ch[0] = V_L_L.L0;
//	ch[1] = V_L_R.L0;


//	ch[0] = C_S.x;
//	ch[1] = 0;
//	ch[2] = C_S.RC_V_x_t;
//	ch[3] = C_S.d_x;
//	ch[4] = C_S.Pitch;
//	ch[5] = C_S.d_Pitch;
	
	
//	ch[0] = Roll_Pid.Iout;
//	ch[1] = Roll_Pid.Output;
//	ch[2] = V_L_L.L0;
//	ch[3] = V_L_R.L0;	
//	ch[4] = INS.Pitch;
//	ch[5] = 0;


//	ch[0] = Splits_Pid.Iout;
//	ch[1] = Splits_Pid.Output;
//	ch[2] = V_L_L.phi0;
//	ch[3] = V_L_R.phi0;	
//	ch[4] = INS.Pitch;
//	ch[5] = 0;



	
	for (uint8_t i = 0; i < 10 ;i++)
	{
		Float_to_Byte(ch[i],byte);
		HAL_UART_Transmit(huart,byte,4,50);	
	}
		
	HAL_UART_Transmit(huart,tail,4,50);
}





