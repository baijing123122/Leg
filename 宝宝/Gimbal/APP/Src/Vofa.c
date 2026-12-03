#include "usart.h"
#include "Gimbal_Task.h"

typedef union
{
    float fdata;
    unsigned long ldata;
} FloatLongType;

//将浮点数f转换为四个字节数据存储放在byte[4]中
void Float_to_Byte(float f,unsigned char byte[])
{
    FloatLongType fl;
    fl.fdata=f;
    byte[0]=(unsigned char)fl.ldata;
    byte[1]=(unsigned char)(fl.ldata>>8);
    byte[2]=(unsigned char)(fl.ldata>>16);
    byte[3]=(unsigned char)(fl.ldata>>24);
}


void JustFloat_Test(UART_HandleTypeDef *huart)	//justfloat 数据协议测试
{
//  float b=2;	//发送的数据 两个通道
	float ch[7];
	
	ch[0] = Gimbal_Status.Pitch_Position[0];
	ch[1] = Gimbal_Status.Pitch_Target;
	ch[2] = Gimbal_Status.Pitch_Omega[0] / PI * 180.0f;
	ch[3] = Pitch_P_Pid.Output;
	
    uint8_t  byte[4]={0};		//float转化为4个字节数据
	uint8_t tail[4]={0x00, 0x00, 0x80, 0x7f};	//帧尾
	
	//向上位机发送两个通道数据
	Float_to_Byte(ch[0],byte);
	HAL_UART_Transmit(huart,byte,4,50);	
	
	Float_to_Byte(ch[1],byte);
	HAL_UART_Transmit(huart,byte,4,50);	
	
	//向上位机发送两个通道数据
	Float_to_Byte(ch[2],byte);
	HAL_UART_Transmit(huart,byte,4,50);	
	
	Float_to_Byte(ch[3],byte);
	HAL_UART_Transmit(huart,byte,4,50);	

	//发送帧尾
	HAL_UART_Transmit(huart,tail,4,50);	//帧尾为 0x00 0x00 0x80 0x7f

}


