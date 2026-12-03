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
	float ch[6];
	
	uint8_t byte[4]={0};		
	uint8_t tail[4]={0x00, 0x00, 0x80, 0x7f};
	
	ch[0] = Dji_3508[0].ecd;
	ch[1] = Dji_3508[0].Angle;
	
	ch[2] = (float)W_S_R.Displacement;
	ch[3] = (float)W_S_R.Delta_Angle;
	ch[4] = Dji_3508[0].Sum_Delta_Angle;

	
	for (uint8_t i = 0; i < 5 ;i++)
	{
		Float_to_Byte(ch[i],byte);
		HAL_UART_Transmit(huart,byte,4,50);	
	}
		
	HAL_UART_Transmit(huart,tail,4,50);
}





