#include "pos_angle.h"


void Motor_Angle_Cal(unsigned short int motor_num,float T)
{
	float  res1, res2;
	static float pos[MOTOR_MAX], pos_old[MOTOR_MAX],cnt[MOTOR_MAX] = {0};
	
	if(!cnt[motor_num])
	{
		pos_old[motor_num]=MOTOR_FEEDBACK[motor_num];
		cnt[motor_num] = 1;
	}	

	pos[motor_num] = MOTOR_FEEDBACK[motor_num];
	
	ANGLE[motor_num].eer=pos[motor_num] - pos_old[motor_num];
		
	if(ANGLE[motor_num].eer>0) 	
	{
		res1=ANGLE[motor_num].eer-T;//反转，自减
		res2=ANGLE[motor_num].eer;
	}	
	else
	{
		res1=ANGLE[motor_num].eer+T;//正转，自加一个周期的角度值（360）
		res2=ANGLE[motor_num].eer;
	}
	
	if(ABS(res1)<ABS(res2)) //不管正反转，肯定是转的角度小的那个是真的
	{
		ANGLE[motor_num].eer_eer = res1;
	}
	else
	{
		ANGLE[motor_num].eer_eer = res2;
	}
	
	ANGLE[motor_num].POS_ABS += ANGLE[motor_num].eer_eer;
	static int x=1;
	if (x==1)
	{
		ANGLE[motor_num].First_POS_ABS = ANGLE[motor_num].POS_ABS;
		x=0;
	}
	pos_old[motor_num]  = pos[motor_num];
}

ANGLE_TypeDef1	ANGLE[8];	
int16_t MOTOR_FEEDBACK[2];