#include "VMC.h"

/*

   ___x
  |      A_____E  
  |y   1 /     \ 4
        /       \
 			 B\ 			/D
 				 \     / 
        2 \   / 3
           \ /
            C

*/

float A_Matrix[2][2];
float Inverse_A_Matrix[2][2];

/*******************************************************************************************************
五连杆虚拟力正逆解
********************************************************************************************************/

void VMC_Calc(float F0,float Tp,float phi0,float phi1,float phi2,float phi3,float phi4,float L0,float *Tp1,float *Tp2)
{
	static float phi12 = 0;
	static float phi32 = 0;
	static float phi34 = 0;

	phi12 = arm_sin_f32(phi1 - phi2);
	phi32 = arm_sin_f32(phi3 - phi2);
	phi34 = arm_sin_f32(phi3 - phi4);
	
	A_Matrix[0][0] = (Thigh_L*arm_sin_f32(phi0 - phi3)*phi12)/phi32;
	A_Matrix[0][1] = (Thigh_L*arm_cos_f32(phi0 - phi3)*phi12)/(L0*phi32);
	A_Matrix[1][0] = (Thigh_L*arm_sin_f32(phi0 - phi2)*phi34)/phi32;
	A_Matrix[1][1] = (Thigh_L*arm_cos_f32(phi0 - phi2)*phi34)/(L0*phi32);
	
	*Tp1 = A_Matrix[0][0]*F0 + A_Matrix[0][1]*Tp;
	*Tp2 = A_Matrix[1][0]*F0 + A_Matrix[1][1]*Tp;
}

void Inverse_VMC_Calc(float Tp1,float Tp2,float phi0,float phi1,float phi2,float phi3,float phi4,float L0,float *Inverse_F0,float *Inverse_Tp)
{
	Inverse_A_Matrix[0][0] = -arm_cos_f32(phi0 - phi2)/Thigh_L*arm_sin_f32(phi1 - phi2);
	Inverse_A_Matrix[0][1] =  arm_cos_f32(phi0 - phi3)/Thigh_L*arm_sin_f32(phi3 - phi4);
	Inverse_A_Matrix[1][0] =  L0*arm_sin_f32(phi0 - phi2)/Thigh_L*arm_sin_f32(phi1 - phi2);
	Inverse_A_Matrix[1][1] = -L0*arm_sin_f32(phi0 - phi3)/Thigh_L*arm_sin_f32(phi3 - phi4);
	
	*Inverse_F0 = Inverse_A_Matrix[0][0]*Tp1 + Inverse_A_Matrix[0][1]*Tp2;
	*Inverse_Tp = Inverse_A_Matrix[1][0]*Tp1 + Inverse_A_Matrix[1][1]*Tp2;
}

/*******************************************************************************************************
腿部数据获取
********************************************************************************************************/

void Long_Leg_Calc(float d_phi1,float d_phi4,float phi1, float phi4, float *L0, float *phi0,float *phi2,float *phi3,float *d_phi0,float *d_L0)
{
	static float x_db = 0;
	static float y_db = 0;
	
	static float d_x_b = 0;
	static float d_y_b = 0;
	
	static float A_0 = 0;
	static float B_0 = 0;
	static float C_0 = 0;
	
	static float A_1 = 0;
	
	static float x_c = 0;
	static float y_c = 0;
	
	x_db = (Thigh_L*arm_cos_f32(phi4) + Joint_L) - Thigh_L*arm_cos_f32(phi1);
	y_db = Thigh_L*(arm_sin_f32(phi4) - arm_sin_f32(phi1));
	
	A_0 = 2*Calf_L*x_db;
	B_0 = 2*Calf_L*y_db;
	C_0 = x_db*x_db + y_db*y_db;
	
	*phi2 = 2*atan2f(B_0 + sqrtf(A_0*A_0 + B_0*B_0 - C_0*C_0),A_0 + C_0);
	
	x_c = Thigh_L*arm_cos_f32(phi1) + Calf_L*arm_cos_f32(*phi2);
	y_c = Thigh_L*arm_sin_f32(phi1) + Calf_L*arm_sin_f32(*phi2);
	
	*phi0 = atan2f(y_c,x_c - Joint_L/2.0f);
	*L0 = sqrtf(powf(x_c - Joint_L/2.0f,2) + powf(y_c,2));
	*phi3 = atan2f(y_c - Thigh_L*arm_sin_f32(phi4),x_c - (Thigh_L*arm_cos_f32(phi4) + Joint_L));
	
	A_1 = (Thigh_L*d_phi1*arm_sin_f32(phi1 - (*phi3)) + Thigh_L*d_phi4*arm_sin_f32((*phi3) - phi4))/(arm_sin_f32((*phi3) - (*phi2)));
	
	d_x_b = -Thigh_L*d_phi1*arm_sin_f32(phi1);
	d_y_b =  Thigh_L*d_phi1*arm_cos_f32(phi1);
	
	*d_L0   = (y_c*(d_y_b + A_1*arm_cos_f32(*phi2)) + (x_c - Joint_L*0.5f)*(d_x_b - A_1*arm_sin_f32(*phi2)))/(*L0);
	*d_phi0 = ((x_c - 0.5f*Joint_L)*(d_y_b + A_1*arm_cos_f32(*phi2) - y_c*(d_x_b - A_1*arm_sin_f32(*phi2))))/((*L0)*(*L0));
}

/*******************************************************************************************************
五连杆逆运动学解算
********************************************************************************************************/

void Inverse_Kinematics_Calc(float L0,float phi0,float *Inverse_phi1,float *Inverse_phi4)
{
	static float A_1 = 0;
	static float B_1 = 0;
	static float C_1 = 0;
	static float D_1 = 0;
	
	static float A_2 = 0;
	static float B_2 = 0;
	static float C_2 = 0;
	static float D_2 = 0;
	static float E_2 = 0;
	static float F_2 = 0;

	static float x_c = 0;
	static float y_c = 0;
	
	x_c = Joint_L*0.5f + L0*arm_cos_f32(phi0);
	y_c = L0*arm_sin_f32(phi0);
	
	A_1 = Thigh_L + x_c;
	B_1 = Thigh_L*Thigh_L - x_c*x_c;
	C_1 = Calf_L*Calf_L - y_c*y_c;
	D_1 = Calf_L*Calf_L + y_c*y_c;
	
	*Inverse_phi1 = 2*atan2f(2*Thigh_L*y_c + sqrtf(2*Thigh_L*Thigh_L*D_1 + 2*x_c*x_c*C_1 - B_1*B_1 - C_1*C_1),A_1*A_1 - C_1);
	
	A_2 = Calf_L + Thigh_L;
	B_2 = Joint_L - x_c;
	C_2 = Calf_L - Thigh_L;
	D_2 = x_c + Thigh_L - Joint_L;
	E_2 = A_2*A_2 - B_2*B_2 - y_c*y_c;
	F_2 = B_2*B_2 - C_2*C_2 + y_c*y_c;
	
	*Inverse_phi4 = Half_Circle_RADIAN(2*atan2f(2*Thigh_L*y_c - sqrtf(E_2*F_2),D_2*D_2 + y_c*y_c - Calf_L*Calf_L));
}

