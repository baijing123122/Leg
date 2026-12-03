#ifndef __POWER_TASK_H
#define __POWER_TASK_H

#include "main.h"

#include "usart.h"

#include "cmsis_os.h"
#include "string.h"
#include "fifo.h"
#include "protocol.h"
#include "Referee.h"
#include <stdbool.h>
#include "Can_Feedback.h"
#include "Check_Task.h"

#define REFEREE_USART_RX_BUF_LENGHT 512
#define REFEREE_FIFO_BUF_LENGTH     1024

#define Robot_ID_Current Robot_Status.robot_id // Robot_ID_Red_Infantry5 Robot_ID_Blue_Infantry5

void USART6_IRQHandler_1(void);


extern TaskHandle_t RefereeTask_Handle;

/* 裁判系统串口双缓冲区 */
extern uint8_t Referee_Buffer[2][REFEREE_USART_RX_BUF_LENGHT];

/* 裁判系统接收数据队列 */
extern fifo_s_t Referee_FIFO;
extern uint8_t Referee_FIFO_Buffer[REFEREE_FIFO_BUF_LENGTH];

/* protocol解析包结构体 */
extern unpack_data_t Referee_Unpack_OBJ;

extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart6_tx;

void Show_CAP_static(void);
void Show_Autoaim_static(void);
void Show_Bullet_static(void);
void Show_Fire_static(void);
void Show_Gyro_static(void);
void Sightglass_flash_show(void);
void Sightglass_static_show(void);
void Sightglass1_static_show(void);
void Sightglass2_static_show(void);
void Sightglass3_static_show(void);
void Sightglass4_static_show(void);
void Sightglass5_static_show(void);
void Autoaim_static_show(void);
void Show_PITCH_static(void);
void Show_Single_static(void);
void Show_PITCH_flash(void);
void Show_aim_static(void);


#endif

