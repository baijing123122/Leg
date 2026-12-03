#include "Referee_Task.h"

//我们学校用的是血量和冷却

/* 裁判系统串口双缓冲区 */
uint8_t Referee_Buffer[2][REFEREE_USART_RX_BUF_LENGHT];


/* 裁判系统接收数据队列 */
fifo_s_t Referee_FIFO;
uint8_t Referee_FIFO_Buffer[REFEREE_FIFO_BUF_LENGTH];

/* protocol解析包结构体 */
unpack_data_t Referee_Unpack_OBJ;

uint16_t UI_PushUp_Counter =0;

void Referee_Init(void)
{
	fifo_s_init(&Referee_FIFO, Referee_FIFO_Buffer, REFEREE_FIFO_BUF_LENGTH); //创建一个缓冲区域
	Referee_StructInit();	
	Referee_UARTInit(Referee_Buffer[0], Referee_Buffer[1], REFEREE_USART_RX_BUF_LENGHT);
}

void Referee_Task(void)
{
	Referee_UnpackFifoData(&Referee_Unpack_OBJ, &Referee_FIFO); //解析所有的裁判系统数据
			if(UI_PushUp_Counter<1000)
		{
			if(UI_PushUp_Counter%11 == 0) Sightglass_static_show();
			if(UI_PushUp_Counter%13 == 0) Sightglass1_static_show();
			if(UI_PushUp_Counter%7  == 0) Sightglass2_static_show();
			if(UI_PushUp_Counter%47 == 0) Sightglass3_static_show();
			if(UI_PushUp_Counter%53 == 0) Sightglass4_static_show();
			if(UI_PushUp_Counter%71 == 0) Sightglass5_static_show();
			if(UI_PushUp_Counter%17 == 0) Show_CAP_static();
			if(UI_PushUp_Counter%19 == 0) Show_Autoaim_static();
			if(UI_PushUp_Counter%31 == 0) Show_Bullet_static();
			if(UI_PushUp_Counter%23 == 0) Show_Fire_static();
			if(UI_PushUp_Counter%29 == 0) Show_Gyro_static();
			if(UI_PushUp_Counter%41 == 0) Show_PITCH_static();
			if(UI_PushUp_Counter%67 == 0) Show_Single_static();
			if(UI_PushUp_Counter%71 == 0) Show_Single_static();
			if(UI_PushUp_Counter%73 == 0)  Autoaim_static_show();
			
		}
		else
		{
			if(UI_PushUp_Counter%5 == 0) Sightglass_flash_show();
			if(UI_PushUp_Counter%3 == 0) Show_PITCH_flash();
		}
	
		if(UI_PushUp_Counter>30000) UI_PushUp_Counter=1000;
	
		if(RestUIflag) UI_PushUp_Counter =0;
		UI_PushUp_Counter++;
	

}

void Sightglass_static_show(void)
{
		UI_Draw_Rectangle(&UI_Graph7.Graphic[0], "11", UI_Graph_Add, 1, UI_Color_Green,7,  43,565+45,  53+102,565);
		UI_Draw_Rectangle(&UI_Graph7.Graphic[1], "12", UI_Graph_Add, 1, UI_Color_Green,7, 200,565+45, 200+231,565);
		UI_Draw_Rectangle(&UI_Graph7.Graphic[2], "13", UI_Graph_Add, 1, UI_Color_Green,5,1084,682+45,1084+133,682);
		UI_Draw_Rectangle(&UI_Graph7.Graphic[3], "14", UI_Graph_Add, 1, UI_Color_Green,5, 755,682+45, 755+110,682);
		UI_Draw_Line (&UI_Graph7.Graphic[4], "15", UI_Graph_Add, 0, UI_Color_Yellow,40,54,770,382,770); 
		UI_Draw_Float(&UI_Graph7.Graphic[5], "16", UI_Graph_Add, 0, UI_Color_Green, 30, 6,  3,388,780,3.1592);
		UI_Draw_Int  (&UI_Graph7.Graphic[6], "17", UI_Graph_Add, 0, UI_Color_Orange,45, 8,150,680, 99);
		UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
}

void Sightglass1_static_show(void)
{
		UI_Draw_Line(&UI_Graph7.Graphic[0], "20", UI_Graph_Add, 0, UI_Color_Pink,  5,  948+16, 540-46, 952+16, 540-46);       //510 950
		UI_Draw_Line(&UI_Graph7.Graphic[1], "21", UI_Graph_Add, 0, UI_Color_Green, 2,  920+16, 540-46, 935+16, 555-46); 
		UI_Draw_Line(&UI_Graph7.Graphic[2], "22", UI_Graph_Add, 0, UI_Color_Green, 2,  920+16, 540-46, 935+16, 525-46); 
		UI_Draw_Line(&UI_Graph7.Graphic[3], "23", UI_Graph_Add, 0, UI_Color_Green, 2,  980+16, 540-46, 965+16, 555-46); 
		UI_Draw_Line(&UI_Graph7.Graphic[4], "24", UI_Graph_Add, 0, UI_Color_Green, 2,  980+16, 540-46, 965+16, 525-46); 
		UI_Draw_Line(&UI_Graph7.Graphic[5], "25", UI_Graph_Add, 0, UI_Color_Green, 2,  920+16, 540-46, 800+16, 540-46); 
		UI_Draw_Line(&UI_Graph7.Graphic[6], "26", UI_Graph_Add, 0, UI_Color_Green, 2,  980+16, 540-46, 1100+16, 540-46); 
	
		UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
}

void Sightglass2_static_show(void)
{
	UI_Draw_Line(&UI_Graph5.Graphic[0], "27", UI_Graph_Add, 0, UI_Color_Pink,  5,  948+16, 540-82-35-11, 952+16, 540-82-35-11);       //510 950
	UI_Draw_Ellipse(&UI_Graph5.Graphic[1], "28", UI_Graph_Add, 0, UI_Color_Green, 2,  950+16, 540-82-35-11, 30, 20);
	UI_Draw_Arc (&UI_Graph5.Graphic[2], "29", UI_Graph_Add, 0, UI_Color_White,  89,  90, 30, 960, 540, 365, 365); //0°线
	UI_Draw_Arc (&UI_Graph5.Graphic[3], "30", UI_Graph_Add, 0, UI_Color_White,  79,  80, 25, 960, 540, 368, 368); //10°线
	UI_Draw_Arc (&UI_Graph5.Graphic[4], "31", UI_Graph_Add, 0, UI_Color_White,  69,  70, 30, 960, 540, 365, 365); //20°线
	UI_PushUp_Graphs(5, &UI_Graph5, Robot_ID_Current);
}

void Sightglass3_static_show(void)
{
	UI_Draw_Arc (&UI_Graph7.Graphic[0], "33", UI_Graph_Add, 0, UI_Color_White,  59,  60, 25, 960, 540, 368, 368); //30°线
	UI_Draw_Arc (&UI_Graph7.Graphic[1], "34", UI_Graph_Add, 0, UI_Color_White,  49,  50, 30, 960, 540, 365, 365); //40°线
	UI_Draw_Arc (&UI_Graph7.Graphic[2], "35", UI_Graph_Add, 0, UI_Color_White,  99, 100, 25, 960, 540, 368, 368); //-10°线
	UI_Draw_Arc (&UI_Graph7.Graphic[3], "36", UI_Graph_Add, 0, UI_Color_White, 109, 110, 30, 960, 540, 365, 365); //-20°线
	UI_Draw_Arc (&UI_Graph7.Graphic[4], "37", UI_Graph_Add, 0, UI_Color_White, 119, 120, 25, 960, 540, 368, 368); //-30°线
	UI_Draw_Arc (&UI_Graph7.Graphic[5], "38", UI_Graph_Add, 0, UI_Color_White, 129, 130, 30, 960, 540, 365, 365); //-40°线
	UI_Draw_Arc (&UI_Graph7.Graphic[6], "39", UI_Graph_Add, 0, UI_Color_White, 129, 130, 0, 960, 540, 365, 365); //-40°线
	UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
}

void Sightglass4_static_show(void)
{
	UI_Draw_Int (&UI_Graph5.Graphic[0], "41", UI_Graph_Add, 0, UI_Color_White,  14, 2, 1288, 550, 0); //0°
	UI_Draw_Int (&UI_Graph5.Graphic[1], "42", UI_Graph_Add, 0, UI_Color_White,  14, 2, 1255, 668, 20); //20°
	UI_Draw_Int (&UI_Graph5.Graphic[2], "43", UI_Graph_Add, 0, UI_Color_White,  14, 2, 1195, 768, 40); //40°
	UI_Draw_Float  (&UI_Graph5.Graphic[3], "44", UI_Graph_Add, 0, UI_Color_White,14, 3, 2, 1240, 435, -20); //-20°
	UI_Draw_Float  (&UI_Graph5.Graphic[4], "45", UI_Graph_Add, 0, UI_Color_White,14, 3, 2, 1185, 335, -40); //-40°
	UI_PushUp_Graphs(5, &UI_Graph5, Robot_ID_Current);
}	

void Sightglass5_static_show(void)
{
	UI_Draw_Rectangle(&UI_Graph1.Graphic[0], "46", UI_Graph_Add, 1, UI_Color_Green,8,1450+5,800+15,1450+170,800-35);
	
	UI_PushUp_Graphs(1, &UI_Graph1, Robot_ID_Current);
}

void Autoaim_static_show(void)
{
//	UI_Draw_Line(&UI_Graph2.Graphic[0], "100", UI_Graph_Add, 0, UI_Color_Pink,  5,  1106, 540-46, 1200, 540-46);       //510 950
//	UI_Draw_Line(&UI_Graph2.Graphic[1], "101" , UI_Graph_Add, 0, UI_Color_Pink, 5,  1106, 717,1108, 717);
		UI_Draw_Rectangle(&UI_Graph1.Graphic[0], "100", UI_Graph_Add, 0, UI_Color_Cyan, 3, 735,380,1150,705);

//		if(rc_ctrl.mouse.press_r==1 && r==0) 
//		{
//			r = 1;
//		`UI_Draw_Rectangle(&UI_Graph1.Graphic[0], "100", UI_Graph_Add, 0, UI_Color_Cyan, 3, 735,380,1150,705);
//		}
//		else if(rc_ctrl.mouse.press_r==1 && r==1)
//		{
//			UI_Draw_Rectangle(&UI_Graph1.Graphic[0], "100", UI_Graph_Change, 0, UI_Color_Yellow, 3, 735,380,1150,705);
//		}
	
		UI_PushUp_Graphs(1, &UI_Graph1, Robot_ID_Current);
	
}

void Show_CAP_static(void)
{
	memset(UI_String.String.stringdata,' ',30);
	UI_Draw_String(&UI_String.String, "003" , UI_Graph_Add, 2, UI_Color_Pink, 25,3,5,65,600,"CAP");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Autoaim_static(void)
{
	memset(UI_String.String.stringdata,' ',30);
	UI_Draw_String(&UI_String.String, "004" , UI_Graph_Add, 2, UI_Color_Pink, 25,8,5,225,600,"Auto_Aim");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Bullet_static(void)
{
	memset(UI_String.String.stringdata,' ',30);
	UI_Draw_String(&UI_String.String, "005" , UI_Graph_Add, 2, UI_Color_Pink, 25,6,5,100,740,"Bullet");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Fire_static(void)
{
	memset(UI_String.String.stringdata,' ',30);
	UI_Draw_String(&UI_String.String, "006" , UI_Graph_Add, 2, UI_Color_Pink, 25,4,5,768,750,"Fire");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Gyro_static(void)
{
	memset(UI_String.String.stringdata,' ',30);
	UI_Draw_String(&UI_String.String, "007" , UI_Graph_Add, 2, UI_Color_Pink, 25,4,5,1106,750,"Gyro");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Single_static(void)
{
	memset(UI_String.String.stringdata,' ',30);
	UI_Draw_String(&UI_String.String, "009" , UI_Graph_Add, 2, UI_Color_Pink, 25,6,5,1450+20,800,"Single");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_PITCH_static(void)
{
	UI_Draw_Arc(&UI_Graph1.Graphic[0], "40", UI_Graph_Add, 1, UI_Color_Cyan,  87,  88, 40, 960, 540, 360, 360);//PITCH
	UI_PushUp_Graphs(1, &UI_Graph1, Robot_ID_Current);
}

void Show_aim_static(void)
{
	UI_Draw_Rectangle(&UI_Graph1.Graphic[0], "49", UI_Graph_Add, 1, UI_Color_Green,8,1450,800,1450+170,800+60);
	UI_PushUp_Graphs(1, &UI_Graph1, Robot_ID_Current);
}

void Show_PITCH_flash(void)
{
//	UI_Draw_Arc(&UI_Graph2.Graphic[0], "40", UI_Graph_Change, 1, UI_Color_Purple,  90-PitchAngle,  91-PitchAngle, 40, 960, 540, 360, 360);//PITCH 
	
//	if(gimbolflag.SingleMode) 	UI_Draw_Rectangle(&UI_Graph2.Graphic[1], "46", UI_Graph_Change, 1, UI_Color_Green,8,1450+5,800+15,1450+170,800-35);
//	else 		UI_Draw_Rectangle(&UI_Graph2.Graphic[1], "46", UI_Graph_Change, 1, UI_Color_Green,0,1450+5,800+15,1450+170,800-35);
	
	UI_PushUp_Graphs(2, &UI_Graph2, Robot_ID_Current);
}

void Sightglass_flash_show(void)
{
	if(Mouse_Flag.Shift)		 
	{
		if(Mouse_Flag.V)  
		{
			UI_Draw_Rectangle(&UI_Graph7.Graphic[0], "11", UI_Graph_Change, 1, UI_Color_Orange, 8,   43, 565+45,   53+102, 565);
		}
		else
			UI_Draw_Rectangle(&UI_Graph7.Graphic[0], "11", UI_Graph_Change, 1, UI_Color_Green, 8,   43, 565+45,   53+102, 565);
	}
	else UI_Draw_Rectangle(&UI_Graph7.Graphic[0], "11", UI_Graph_Change, 1, UI_Color_Green, 0,   43, 565+45,   53+102, 565);
	
//	if(gimbolflag.AutoShootflag) UI_Draw_Rectangle(&UI_Graph7.Graphic[1], "12", UI_Graph_Change, 1, UI_Color_Green, 8,  200, 565+45,  200+231, 565);
//	else UI_Draw_Rectangle(&UI_Graph7.Graphic[1], "12", UI_Graph_Change, 1, UI_Color_Green, 0,  200, 565+45,  200+231, 565);

	if(Chassis_State == Gyro)UI_Draw_Rectangle(&UI_Graph7.Graphic[2], "13", UI_Graph_Change, 1, UI_Color_Green, 8, 1084, 715+45, 1084+133, 715);
	else UI_Draw_Rectangle(&UI_Graph7.Graphic[2], "13", UI_Graph_Change, 1, UI_Color_Green, 0, 1084, 715+45, 1084+133, 715);
	
//	if(gimbolflag.ShootMode)	UI_Draw_Rectangle(&UI_Graph7.Graphic[3], "14", UI_Graph_Change, 1, UI_Color_Green, 8, 755, 715+45, 755+110, 715);
//	else UI_Draw_Rectangle(&UI_Graph7.Graphic[3], "14", UI_Graph_Change, 1, UI_Color_Green, 0,  755, 715+45,  755+110, 715);

	int x = (int)(pm01_od.v_out/100.0f/27.574f*328.0f);
	UI_Draw_Line(&UI_Graph7.Graphic[4], "15", UI_Graph_Change,  0, UI_Color_Yellow, 40,54, 770, 54+x, 770); 
	
	float precent = pm01_od.v_out/100.0f/27.574f*100;
	if(precent>100) precent = 100;
	UI_Draw_Float(&UI_Graph7.Graphic[5], "16", UI_Graph_Change, 0, UI_Color_Green, 	30, 6,   3,  388, 780, precent);
	
	int danwan = Projectile_Allowance.projectile_allowance_17mm;
	if (danwan>60000) danwan = 0;
	UI_Draw_Int  (&UI_Graph7.Graphic[6], "17", UI_Graph_Change, 0, UI_Color_Orange,	45, 8, 150,  680, danwan);
	
	UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
}

uint16_t this_time_rx_len = 0;

//接收数据
void USART6_IRQHandler_1(void)
{
	if(huart6.Instance->SR & UART_FLAG_RXNE)
	{
			__HAL_UART_CLEAR_PEFLAG(&huart6);
	}
	else if(USART6->SR & UART_FLAG_IDLE)
	{
		static uint16_t this_time_rx_len = 0;

		__HAL_UART_CLEAR_PEFLAG(&huart6);

		if ((hdma_usart6_rx.Instance->CR & DMA_SxCR_CT) == RESET)
		{
				__HAL_DMA_DISABLE(&hdma_usart6_rx);
				this_time_rx_len = REFEREE_USART_RX_BUF_LENGHT - hdma_usart6_rx.Instance->NDTR;
				hdma_usart6_rx.Instance->NDTR = REFEREE_USART_RX_BUF_LENGHT;
				hdma_usart6_rx.Instance->CR |= DMA_SxCR_CT;
				__HAL_DMA_ENABLE(&hdma_usart6_rx);
				fifo_s_puts(&Referee_FIFO, (char*)Referee_Buffer[1], this_time_rx_len);
		}
		else
		{
				__HAL_DMA_DISABLE(&hdma_usart6_rx);
				this_time_rx_len = REFEREE_USART_RX_BUF_LENGHT - hdma_usart6_rx.Instance->NDTR;
				hdma_usart6_rx.Instance->NDTR = REFEREE_USART_RX_BUF_LENGHT;
				DMA1_Stream1->CR &= ~(DMA_SxCR_CT);
				__HAL_DMA_ENABLE(&hdma_usart6_rx);
				fifo_s_puts(&Referee_FIFO, (char*)Referee_Buffer[0], this_time_rx_len);
		}
	}
}

//// 爆发优先热量打表
//static const float booster_burst_first_heat_max[10] = {170.0f,
//                                                       180.0f,
//                                                       190.0f,
//                                                       200.0f,
//                                                       210.0f,
//                                                       220.0f,
//                                                       230.0f,
//                                                       240.0f,
//                                                       250.0f,
//                                                       260.0f,};

//// 爆发优先冷却打表
//static const float booster_burst_first_heat_cd[10] = {5.0f,
//                                                      7.0f,
//                                                      9.0f,
//                                                      11.0f,
//                                                      12.0f,
//                                                      13.0f,
//                                                      14.0f,
//                                                      16.0f,
//                                                      18.0f,
//                                                      20.0f,};

//// 冷却优先热量打表
//static const float booster_cd_first_heat_max[10] = {40.0f,
//                                                    48.0f,
//                                                    56.0f,
//                                                    64.0f,
//                                                    72.0f,
//                                                    80.0f,
//                                                    88.0f,
//                                                    96.0f,
//                                                    114.0f,
//                                                    120.0f,};

//// 冷却优先冷却打表
//static const float booster_cd_first_heat_cd[10] = {12.0f,
//                                                   14.0f,
//                                                   16.0f,
//                                                   18.0f,
//                                                   20.0f,
//                                                   22.0f,
//                                                   24.0f,
//                                                   26.0f,
//                                                   28.0f,
//                                                   30.0f,};
