#ifndef __VOFA_H
#define __VOFA_H

#include "main.h"

#include "usbd_cdc_if.h"
#include "Ins_Task.h"
#include "Can_Feedback.h"
#include "usart.h"
#include "Chassis_Task.h"



typedef union
{
  float fdata;
  unsigned long ldata;
}FloatLongType;

extern uint8_t Vofa_data[8];
void JustFloat_Test(UART_HandleTypeDef *huart);

#endif


