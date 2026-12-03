/*

VMC学习笔记

VMC虚拟力控制 = 运动学逆解 + 腿高PID

1. 将整条腿抽象为由虚拟弹簧和虚拟阻尼器构成的数学模型

	 弹簧项 = Kp * (期望足端位置 - 当前足端位置)

 	 阻尼项 = Kd * (期望足端速度 - 当前足端速度)
		
	 输出的结果就是足端要模拟的这两个弹簧阻尼器所要对地面施加的期望力（虚拟力）

2. 计算雅可比矩阵

	 将这个虚拟力通过转换算法转换成电机扭矩期望值
	 
	 在这里，Jacobian矩阵描述了机器人关节速度和末端速度之间的映射关系和机器人关节扭矩和末端力之间的映射关系
	 
   ___x
  |      A_____E  
  |y   1 /  5  \ 4    / \
        /       \    / | \
			 B\ 		  /D     |    F0向上为正
				 \     /       |
        2 \   / 3      |
           \ /
            C
     ----->   逆时针Tp为正
	 
*/
#include "VMC.h"

float J_T_R_M[2][2];
float I_J_T_R_M[2][2];

//关节力矩和虚拟力之间的映射关系
//F0 : 虚拟腿的轴向力
//Tp : 虚拟腿末端的偏转角力矩 
void VMC_Caluate_L(Joint_t *Joint,Actual_Leg_t *A_L,Virtual_Leg_t *V_L_L)
{
  static float phi0,L0,phi1,phi2,phi3,phi4,F0,Tp;
	
	phi0 = V_L_L->phi0;
	  L0 = V_L_L->L0;
	phi1 = Joint->phi1;
	phi2 = Joint->phi2;
	phi3 = Joint->phi3;
	phi4 = Joint->phi4;
	  F0 = V_L_L->F0;
	  Tp = V_L_L->Tp - Splits_Pid.Output;
	
	J_T_R_M[0][0] = L1 * arm_sin_f32(phi0 - phi3) * arm_sin_f32(phi1 - phi2)/ arm_sin_f32(phi3 - phi2);
	J_T_R_M[0][1] = L1 * arm_cos_f32(phi0 - phi3) * arm_sin_f32(phi1 - phi2)/ (L0 * arm_sin_f32(phi3 - phi2));
	J_T_R_M[1][0] = L4 * arm_sin_f32(phi0 - phi2) * arm_sin_f32(phi3 - phi4)/ arm_sin_f32(phi3 - phi2);
	J_T_R_M[1][1] = L4 * arm_cos_f32(phi0 - phi2) * arm_sin_f32(phi3 - phi4)/ (L0 * arm_sin_f32(phi3 - phi2));

	A_L->T_A = J_T_R_M[0][0]*F0 + J_T_R_M[0][1]*Tp;
  A_L->T_E = J_T_R_M[1][0]*F0 + J_T_R_M[1][1]*Tp;
}


void VMC_Caluate_R(Joint_t *Joint,Actual_Leg_t *A_L,Virtual_Leg_t *V_L_R)
{
  static float phi0,L0,phi1,phi2,phi3,phi4,F0,Tp;
	
	phi0 = V_L_R->phi0;
	L0   = V_L_R->L0;
	phi1 = Joint->phi1;
	phi2 = Joint->phi2;
	phi3 = Joint->phi3;
	phi4 = Joint->phi4;
	 F0  = V_L_R->F0;
	 Tp  = -V_L_R->Tp - Splits_Pid.Output;
	
	J_T_R_M[0][0] = L1 * arm_sin_f32(phi0 - phi3) * arm_sin_f32(phi1 - phi2)/ arm_sin_f32(phi3 - phi2);
	J_T_R_M[0][1] = L1 * arm_cos_f32(phi0 - phi3) * arm_sin_f32(phi1 - phi2)/ (L0 * arm_sin_f32(phi3 - phi2));
	J_T_R_M[1][0] = L4 * arm_sin_f32(phi0 - phi2) * arm_sin_f32(phi3 - phi4)/ arm_sin_f32(phi3 - phi2);
	J_T_R_M[1][1] = L4 * arm_cos_f32(phi0 - phi2) * arm_sin_f32(phi3 - phi4)/ (L0 * arm_sin_f32(phi3 - phi2));

	A_L->T_A = J_T_R_M[0][0]*F0 + J_T_R_M[0][1]*Tp;
  A_L->T_E = J_T_R_M[1][0]*F0 + J_T_R_M[1][1]*Tp;
}

float A_Matrix[2][2];
void VMC_Calc(float F0,float Tp,float phi0,float phi1,float phi2,float phi3,float phi4,float L0,float *Tp1,float *Tp2)
{
	static float phi12 = 0;
	static float phi32 = 0;
	static float phi34 = 0;

	phi12 = arm_sin_f32(phi1 - phi2);
	phi32 = arm_sin_f32(phi3 - phi2);
	phi34 = arm_sin_f32(phi3 - phi4);
	
	A_Matrix[0][0] = (L1*arm_sin_f32(phi0 - phi3)*phi12)/phi32;
	A_Matrix[0][1] = (L1*arm_cos_f32(phi0 - phi3)*phi12)/(L0*phi32);
	A_Matrix[1][0] = (L4*arm_sin_f32(phi0 - phi2)*phi34)/phi32;
	A_Matrix[1][1] = (L4*arm_cos_f32(phi0 - phi2)*phi34)/(L0*phi32);
	
	*Tp1 = A_Matrix[0][0]*F0 + A_Matrix[0][1]*Tp;
	*Tp2 = A_Matrix[1][0]*F0 + A_Matrix[1][1]*Tp;
}

