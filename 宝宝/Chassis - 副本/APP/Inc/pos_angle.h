#ifndef __POS_ANGLE_H
#define __POS_ANGLE_H

#include "main.h"
#define MOTOR_MAX 8
#define ABS(x)	( (x>0) ? (x) : (-x) )



typedef struct  //计算转过的角度
{
	float POS_GAOL;	//目标位置
	float POS_ABS;	//绝对位置0
	float POS_OFFSET;
	float eer;
	float eer_eer;
	float First_POS_ABS;
	float Put_POS_ABS;
	float MARK;
	float Flag;
	float Length;
}ANGLE_TypeDef1;


extern int16_t MOTOR_FEEDBACK[2];
extern ANGLE_TypeDef1 ANGLE[8];	
void Motor_Angle_Cal(unsigned short int motor_num,float T);


#endif
