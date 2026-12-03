#include "Check_Task.h"

Controlled_State_t Controlled_State;

KFP KFP_FN[2];

void Check_Init(void)
{
	KFP_FN[0].Q_k = 0.001f;
	KFP_FN[0].R_k = 10.0f;
	
	KFP_FN[1].Q_k = 0.001f;
	KFP_FN[1].R_k = 10.0f;
}

void Check_Task(void)
{
	if(DM_8009[0].state==1&&DM_8009[1].state==1&&DM_8009[2].state==1&&DM_8009[3].state==1)
	{
		if(switch_is_down(Rc_Ctrl.rc.s[0]))
		{
			Controlled_State = STOP;
		}
		else if(switch_is_mid(Rc_Ctrl.rc.s[0]))
		{
			Controlled_State = MOUSE;
		}
		else if(switch_is_up(Rc_Ctrl.rc.s[0]))
		{
			Controlled_State = RC;
		}
		else
		{
			Controlled_State = STOP;
		}
	}
	else
	{
		Controlled_State = STOP;
		Enable_Motor_Mode(&hcan1,0x01);
		Enable_Motor_Mode(&hcan1,0x02);
		Enable_Motor_Mode(&hcan2,0x03);
		Enable_Motor_Mode(&hcan2,0x04);
	}
	
	Ground_Detection();
	
	Ready_Buzzer();
}

/*******************************************************************************************************
³õÊ¼»¯Íê³ÉÌáÊ¾Òô
********************************************************************************************************/
int Ready_Buzzer_Flag = 0;

void Ready_Buzzer(void)
{
	static int Ready_Buzzer_Time = 0;
	
	if(Ready_Buzzer_Flag == 1)
	{
		Buzzer_On(1,20000);
		
		Ready_Buzzer_Time++;
		
		if(Ready_Buzzer_Time>=20)
		{
			Ready_Buzzer_Flag = 0;
			Ready_Buzzer_Time = 0;
			
			Buzzer_Off();
		}
	}
}

/*******************************************************************************************************
ÀëµØ¼ì²â
********************************************************************************************************/
float Inverse_FN[2];

void Ground_Detection(void)
{
	static float P[2];
	static float dd_z_w[2];
	
	if(Controlled_State != STOP)
	{
		Inverse_VMC_Calc(Leg[0].T_A,Leg[0].T_E,Leg[0].phi0,Leg[0].phi1,Leg[0].phi2,Leg[0].phi3,Leg[0].phi4,Leg[0].L0,&Leg[0].Inverse_F0,&Leg[0].Inverse_Tp);
		Inverse_VMC_Calc(Leg[1].T_A,Leg[1].T_E,Leg[1].phi0,Leg[1].phi1,Leg[1].phi2,Leg[1].phi3,Leg[1].phi4,Leg[1].L0,&Leg[1].Inverse_F0,&Leg[1].Inverse_Tp);
		
		P[0] = Leg[0].Inverse_F0*arm_cos_f32(Leg[0].theta) + Leg[0].Inverse_Tp*arm_sin_f32(Leg[0].theta)/Leg[0].L0;
		P[1] = Leg[1].Inverse_F0*arm_cos_f32(Leg[1].theta) + Leg[1].Inverse_Tp*arm_sin_f32(Leg[1].theta)/Leg[1].L0;
		
		dd_z_w[0] = INS.MotionAccel_b[2] - (Leg[0].d_L0/2.0f)*arm_cos_f32(Leg[0].theta) + 2*Leg[0].d_L0*Leg[0].d_theta*arm_sin_f32(Leg[0].theta) + Leg[0].L0*(Leg[0].d_theta/2)*arm_sin_f32(Leg[0].theta) + Leg[0].L0*Leg[0].theta*Leg[0].theta*arm_cos_f32(Leg[0].theta);
		dd_z_w[1] = INS.MotionAccel_b[2] - (Leg[1].d_L0/2.0f)*arm_cos_f32(Leg[1].theta) + 2*Leg[1].d_L0*Leg[1].d_theta*arm_sin_f32(Leg[1].theta) + Leg[1].L0*(Leg[1].d_theta/2)*arm_sin_f32(Leg[1].theta) + Leg[1].L0*Leg[1].theta*Leg[1].theta*arm_cos_f32(Leg[1].theta);
	
		Inverse_FN[0] = kalmanFilter(&KFP_FN[0],P[0] - dd_z_w[0]*0.24f);
		Inverse_FN[1] = kalmanFilter(&KFP_FN[1],P[1] - dd_z_w[1]*0.24f);
	}
	else
	{
		Inverse_FN[0] = 0;
		Inverse_FN[1] = 0;
	}
}

/*******************************************************************************************************
¿¨¶ûÂüÒ»½×ÂË²¨
********************************************************************************************************/
float kalmanFilter(KFP *kfp,float input)
{
	kfp->Now_P = kfp->LastP + kfp->Q_k;
	kfp->Kg = kfp->Now_P  / (kfp->Now_P + kfp->R_k);
	kfp->out = kfp->out + kfp->Kg * (input -kfp->out);
	kfp->LastP = (1-kfp->Kg) * kfp->Now_P;
	return kfp->out;
}

