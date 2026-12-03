#ifndef __BOARD_CAN_TASK_H
#define __BOARD_CAN_TASK_H

#include "main.h"

#include "Remote_Control.h"
#include "bsp_can.h"
#include "can.h"
#include "Ins_Task.h"
#include "cmsis_os.h"
#include "Can_Feedback.h"
#include "Gimbal_Task.h"

void Board_Can_Task(void);

void Send_Rc(void);

void Send_Message(void);

#endif
