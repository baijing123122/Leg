#include "Kinematics.h"

/*

伸展状态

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



收腿状态
	    B           D
     \ \1     4/ /
      \ \A___E/ /
       \   5   / 
 	   2  \     / 3
         \   /
		      \	/
		       C

*/


/* 逆解 已知足端X，Y坐标，求得关节角度，即电机所需转到的角度 */
void Leg_InverseKinematics(Actual_Leg_t *A_L , Joint_t *Joint)
{
	//腿逆解算
	float temp_a,temp_b,temp_c,temp_d,temp_e,temp_f;
	float phi1_1,phi1_2,phi4_1,phi4_2;
	
	//足端X,Y坐标(算出的几个参数)
	temp_a = 2 * A_L -> C_X * L1;
	temp_b = 2 * A_L -> C_Y * L1;
	temp_c = A_L -> C_X * A_L -> C_X + A_L -> C_Y * A_L -> C_Y  + L1 * L1 - L2 * L2;

	temp_d = 2 * (A_L-> C_X - L5) * L4;
	temp_e = 2 *  A_L-> C_Y * L4;
	temp_f = (A_L-> C_X - L5) * (A_L-> C_X - L5) + A_L-> C_Y * A_L-> C_Y + L4 * L4 - L3 * L3;

	//算出两个关节电机的转动应转角度
	phi1_1 = 2 * atan2f((temp_b + sqrt((temp_a * temp_a) + (temp_b * temp_b) - (temp_c * temp_c))) , (temp_a + temp_c));
	phi1_2 = 2 * atan2f((temp_b - sqrt((temp_a * temp_a) + (temp_b * temp_b) - (temp_c * temp_c))) , (temp_a + temp_c));
	phi4_1 = 2 * atan2f((temp_e + sqrt((temp_d * temp_d) + temp_e * temp_e - (temp_f * temp_f))) , (temp_d + temp_f));
	phi4_2 = 2 * atan2f((temp_e - sqrt((temp_d * temp_d) + temp_e * temp_e - (temp_f * temp_f))) , (temp_d + temp_f));	
	
	//先把解限制在0~2PI中
	Limit(phi1_1 ,0, 2 * PI);
	Limit(phi1_2 ,0, 2 * PI);
	Limit(phi4_1 ,0, 2 * PI);
	Limit(phi4_2 ,0, 2 * PI);

	//算出关节角度
	if (phi1_1 >= PI /2)
	{
		Joint -> Inverse_phi1 = phi1_1;
	}
	
	else if (phi1_2 >= PI /2)
	{
		Joint -> Inverse_phi1 = phi1_2;
	}
	
	if(phi4_1 <= PI /2)
	{
		Joint -> Inverse_phi4 = phi4_1;
	}		
	
	else if (phi4_2 <= PI /2)
	{
		Joint -> Inverse_phi4 = phi4_2;
	}	
}


/* 正解 已知关节角度，求得各点X,Y坐标 ,极坐标, 进而得到各种角度与角速度 */
void Leg_ForwardKinematics(Joint_t *Joint , Actual_Leg_t *A_L , Virtual_Leg_t *V_L )
{	

	float phi1,phi2,phi3,phi4;
	float d_phi1,d_phi2,d_phi4;
	float B_X,B_Y,d_B_X,d_B_Y;
	float C_X,C_Y,d_C_X,d_C_Y;
	float D_X,D_Y,d_D_X,d_D_Y;
	
	phi1 = Joint->phi1;
	phi4 = Joint->phi4;
	d_phi1 = Joint->d_phi1;
	d_phi4 = Joint->d_phi4;
	
	
	//算出B,D点坐标
	A_L->B_X = L1 * arm_cos_f32(phi1);
	A_L->B_Y = L1 * arm_sin_f32(phi1);
	A_L->D_X = L5 + L4 * arm_cos_f32(phi4);
	A_L->D_Y = L4 * arm_sin_f32(phi4);
	
	d_B_X = -d_phi1 * L1 * arm_sin_f32(phi1);	
	d_B_Y =  d_phi1 * L1 * arm_cos_f32(phi1);	
	d_D_X = -d_phi4 * L4 * arm_sin_f32(phi4);	
	d_D_Y =  d_phi4 * L4 * arm_cos_f32(phi4);	

	B_X  = A_L->B_X;
	B_Y  = A_L->B_Y;
	D_X  = A_L->D_X;
	D_Y  = A_L->D_Y;
	
		
	//算出膝关节与X轴的夹角
	float a = 2 * (D_X - B_X) * L2;
	float b = 2 * (D_Y - B_Y) * L2;
	float L_BD = sqrt((B_X - D_X) * (B_X - D_X) + (B_Y - D_Y) * (B_Y - D_Y));
	float c = L3 * L3 - L2 * L2 - L_BD * L_BD;
	float sqrt_term = sqrt(b*b + a*a - c*c);
	
	Joint->phi2 =  2 * atan2f((b + sqrt_term),(a - c));	
	
	phi2 = Joint->phi2;
	
	//C点直角坐标（以髋关节中点为零点）
	A_L->C_X = L1 * arm_cos_f32(phi1) + L2 * arm_cos_f32(phi2);
	A_L->C_Y = L1 * arm_sin_f32(phi1) + L2 * arm_sin_f32(phi2);
	
	C_X = A_L->C_X;
	C_Y = A_L->C_Y;
		
	//算出phi3
	Joint->phi3 = atan2f(C_Y - L4 * arm_sin_f32(phi4) , C_X - (L4*arm_cos_f32(phi4) + L5));

	phi3 = Joint->phi3;

	//算出d_phi2（公式出自玺佬开源）
	Joint->d_phi2 = ((d_D_X - d_B_X) * arm_cos_f32(phi3) + (d_D_Y - d_B_Y) * arm_sin_f32(phi3)) / (L2 * arm_sin_f32(phi3 - phi2));

	d_phi2 = Joint->d_phi2;

	d_C_X = -L1 * d_phi1 * arm_sin_f32(phi1) - L2 * d_phi2 * arm_sin_f32(phi2);
	d_C_Y =  L1 * d_phi1 * arm_cos_f32(phi1) + L2 * d_phi2 * arm_cos_f32(phi2);

	//算出虚拟腿的极坐标（L0,phi0）
	V_L-> L0 = sqrtf((C_X - L5 / 2.0f) * (C_X - L5 / 2.0f) + C_Y * C_Y);
	V_L-> phi0 = atan2f(C_Y ,C_X - L5*0.5f);
	
	V_L-> d_L0 = ((C_X - L5 * 0.5f) * d_C_X + C_Y * d_C_Y) / V_L-> L0;
	
//	V_L-> d_phi0 = ((C_X - L5 * 0.5f) * d_C_Y - C_Y * d_C_X) / (C_Y * C_Y + (C_X - L5 * 0.5f) * (C_X - L5 * 0.5f));


	float A_1 = (L1*d_phi1*arm_sin_f32(phi1 - (phi3)) + L1*d_phi4*arm_sin_f32((phi3) - phi4))/(arm_sin_f32((phi3) - (phi2)));

	V_L-> d_phi0 = ((C_X - 0.5f*L5)*(d_B_Y + A_1*arm_cos_f32(phi2) - C_Y*(d_B_X - A_1*arm_sin_f32(phi2))))/((V_L->L0)*(V_L->L0));


}
