#include "Vofa.h"

TypedefVofa Send_Array[7];

extern UART_HandleTypeDef huart1;

/*******************************************************************************************************
对VOFA传输的数据结构体进行初始化
********************************************************************************************************/

void Vofa_Init(void)
{
	Send_Array[6].v_u8[0] = 0x00;
	Send_Array[6].v_u8[1] = 0x00;
	Send_Array[6].v_u8[2] = 0x80;
	Send_Array[6].v_u8[3] = 0x7F;
}

/*******************************************************************************************************
VOFA发送函数
********************************************************************************************************/

void Vofa_Send_Message(void)
{
	Send_Array[0].v_f = wheel_speed;
	Send_Array[1].v_f = Body.d_x;
	Send_Array[2].v_f = Body.x;
	Send_Array[3].v_f = Inverse_FN[0];
	Send_Array[4].v_f = Inverse_FN[1];
	Send_Array[5].v_f = INS.Pitch;

//  CDC_Transmit_FS(&Send_Array[0].v_u8[0],4*7);
	HAL_UART_Transmit_DMA(&huart1, &Send_Array[0].v_u8[0], 4*7);
}
