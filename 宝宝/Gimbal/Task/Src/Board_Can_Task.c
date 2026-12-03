#include "Board_Can_Task.h"

void Board_Can_Task(void)
{
//	Send_Rc();
//	Send_Message();
}	

void Send_Rc(void)
{
	uint8_t Data[8];
	
	Data[0] = Rc_Ctrl.rc.ch[0]>>8;
	Data[1] = Rc_Ctrl.rc.ch[0]&0x00FF;
	Data[2] = Rc_Ctrl.rc.ch[1]>>8;
	Data[3] = Rc_Ctrl.rc.ch[1]&0x00FF;
	Data[4] = Rc_Ctrl.rc.ch[4]>>8;
	Data[5] = Rc_Ctrl.rc.ch[4]&0x00FF;
	Data[6] = Rc_Ctrl.rc.s[0];	
	Data[7] = Rc_Ctrl.rc.s[1];
	
	Can_TxMessage(&hcan1,0x111,0x08,Data);
}

void Send_Message(void)
{   
	uint8_t Data[8];
	
	Data[0]= Rc_Ctrl.key.v>>8;
	Data[1]= Rc_Ctrl.key.v&0x00FF;
	Data[2]= (int16_t)(Dji6020_Yaw_Motor.ecd) >> 8;
	Data[3]= (int16_t)(Dji6020_Yaw_Motor.ecd);
	
	Can_TxMessage(&hcan1,0x112,0x08,Data);

}



