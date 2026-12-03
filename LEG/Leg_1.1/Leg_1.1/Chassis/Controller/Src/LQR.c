#include "LQR.h"

//float K_Tw_l[10] = {0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0};
//float K_Tw_r[10] = {0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0};
float K_Tw_l[10] = {-3.2185,  -19.004,  -67.473,  -8.4155,  -63.605,  -7.6239,  -10.867,  -1.8992,  -79.881,  -4.9484};
float K_Tw_r[10] = {-3.2185,  -19.004,  67.473,  8.4155,  -10.867,  -1.8992,  -63.605,  -7.6239,  -79.881,  -4.9484};
	
//float K_Tb_l[10] = {0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0};
//float K_Tb_r[10] = {0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0};
float K_Tb_l[10] = {1.5642,  9.2395,  -78.903,  -9.4637,  50.74,  5.1335,  -11.784,  -0.21473,  -149.11,  -6.7526};
float K_Tb_r[10] = {1.5642,  9.2395,  78.903,  9.4637,  -11.784,  -0.21473,  50.74,  5.1335,  -149.11,  -6.7526};

float REAL_K[4][10];

//定义拟合增益矩阵
float AB_K[40][6] = { 
     -2.8128,  -13.128,  10.613,  20.242,  -7.171,  -11.439,
     -28.005,  -43.52,  113.58,  133.53,  -139.72,  -103.2,
     -72.298,  53.06,  -2.9422,  -106.87,  -19.718,  1.4151,
     -8.9247,  3.4324,  0.83734,  -5.4466,  -0.1822,  -2.044,
     -48.838,  -105.94,  6.1706,  75.885,  30.075,  -8.9838,
     -5.2544,  -18.667,  4.995,  1.2153,  8.7154,  -7.1807,
     0.23685,  -5.5406,  -61.357,  15.027,  35.29,  -19.727,
     -0.28175,  -2.8203,  -5.7359,  10.796,  -10.744,  -1.9825,
     -123.94,  257.87,  -4.2964,  -52.479,  -97.174,  98.7,
     -6.6226,  7.1147,  2.2348,  4.2563,  -6.4665,  1.9201,
     -2.8128,  10.613,  -13.128,  -11.439,  -7.171,  20.242,
     -28.005,  113.58,  -43.52,  -103.2,  -139.72,  133.53,
     72.298,  2.9422,  -53.06,  -1.4151,  19.718,  106.87,
     8.9247,  -0.83734,  -3.4324,  2.044,  0.1822,  5.4466,
     0.23685,  -61.357,  -5.5406,  -19.727,  35.29,  15.027,
     -0.28175,  -5.7359,  -2.8203,  -1.9825,  -10.744,  10.796,
     -48.838,  6.1706,  -105.94,  -8.9838,  30.075,  75.885,
     -5.2544,  4.995,  -18.667,  -7.1807,  8.7154,  1.2153,
     -123.94,  -4.2964,  257.87,  98.7,  -97.174,  -52.479,
     -6.6226,  2.2348,  7.1147,  1.9201,  -6.4665,  4.2563,
     2.1459,  8.8305,  -11.384,  -22.63,  16.648,  1.974,
     20.03,  29.701,  -105.88,  -134.87,  165.17,  58.144,
     -74.147,  -40.939,  -8.4273,  98.675,  18.908,  5.6868,
     -9.2053,  -2.5279,  0.077281,  5.8701,  0.17045,  -0.97071,
     57.069,  -41.936,  -4.2141,  23.014,  37.624,  0.11004,
     6.0182,  -2.2586,  -3.9631,  4.6037,  -0.40447,  2.8825,
     1.5326,  8.5536,  -71.455,  -19.774,  -27.174,  -13.118,
     0.38535,  2.8173,  -2.4393,  -11.439,  10.16,  -19.172,
     -114.12,  -253.2,  8.5599,  176.88,  26.05,  79.263,
     -5.6071,  -6.8562,  -1.0583,  0.62407,  3.489,  4.5587,
     2.1459,  -11.384,  8.8305,  1.974,  16.648,  -22.63,
     20.03,  -105.88,  29.701,  58.144,  165.17,  -134.87,
     74.147,  8.4273,  40.939,  -5.6868,  -18.908,  -98.675,
     9.2053,  -0.077281,  2.5279,  0.97071,  -0.17045,  -5.8701,
     1.5326,  -71.455,  8.5536,  -13.118,  -27.174,  -19.774,
     0.38535,  -2.4393,  2.8173,  -19.172,  10.16,  -11.439,
     57.069,  -4.2141,  -41.936,  0.11004,  37.624,  23.014,
     6.0182,  -3.9631,  -2.2586,  2.8825,  -0.40447,  4.6037,
     -114.12,  8.5599,  -253.2,  79.263,  26.05,  176.88,
     -5.6071,  -1.0583,  -6.8562,  4.5587,  3.489,  0.62407};

void LQR_Calc(bool l_mode,float s,float d_s,float phi,float d_phi,float theta_ll,float d_theta_ll,float theta_lr,float d_theta_lr,float theta_b,float d_theta_b,float *T_wl,float *T_wr,float *T_bl,float *T_br)
{
	if(l_mode == 0)
	{
		*T_wl =   +(0        -s                                          )*K_Tw_l[0]  +Max_Output(Body.x_speed_t-d_s      ,     1.5f)*K_Tw_l[1] 
	            +Max_Output(Find_Min_RADIAN(phi,Body.Yaw_Target) , 1.0f)*K_Tw_l[2]  +(Body.Yaw_Speed_Target           -d_phi      )*K_Tw_l[3]
					  	+(0        -theta_ll                                   )*K_Tw_l[4]  +(0                               -d_theta_ll )*K_Tw_l[5]
						  +(0        -theta_b                                    )*K_Tw_l[8]  +(0                               -d_theta_b  )*K_Tw_l[9];
		
		*T_wr =   +(0        -s                                          )*K_Tw_r[0]  +Max_Output(Body.x_speed_t-d_s      ,     1.5f)*K_Tw_r[1] 
	            +Max_Output(Find_Min_RADIAN(phi,Body.Yaw_Target) , 1.0f)*K_Tw_r[2]  +(Body.Yaw_Speed_Target           -d_phi      )*K_Tw_r[3]
							+(0        -theta_lr                                   )*K_Tw_r[6]  +(0                               -d_theta_lr )*K_Tw_r[7]
						  +(0        -theta_b                                    )*K_Tw_r[8]  +(0                               -d_theta_b  )*K_Tw_r[9];
		
		*T_bl =   +(0        -s                                          )*K_Tb_l[0]  +Max_Output(Body.x_speed_t-d_s      ,     1.5f)*K_Tb_l[1] 
	            +Max_Output(Find_Min_RADIAN(phi,Body.Yaw_Target) , 1.0f)*K_Tb_l[2]  +(Body.Yaw_Speed_Target           -d_phi      )*K_Tb_l[3]
				  		+(0        -theta_ll                                   )*K_Tb_l[4]  +(0                               -d_theta_ll )*K_Tb_l[5]
						  +(0        -theta_b                                    )*K_Tb_l[8]  +(0                               -d_theta_b  )*K_Tb_l[9];
		
		*T_br =   +(0        -s                                          )*K_Tb_r[0]  +Max_Output(Body.x_speed_t-d_s      ,     1.5f)*K_Tb_r[1] 
	            +Max_Output(Find_Min_RADIAN(phi,Body.Yaw_Target) , 1.0f)*K_Tb_r[2]  +(Body.Yaw_Speed_Target           -d_phi      )*K_Tb_r[3]
							+(0        -theta_lr                                   )*K_Tb_r[6]  +(0                               -d_theta_lr )*K_Tb_r[7]
						  +(0        -theta_b                                    )*K_Tb_r[8]  +(0                               -d_theta_b  )*K_Tb_r[9];
	}
	else if(l_mode == 1)
	{
		*T_wl =   +(0        -s                                          )*REAL_K[0][0]  +Max_Output(Body.x_speed_t-d_s      ,     1.5f)*REAL_K[0][1] 
	            +Max_Output(Find_Min_RADIAN(phi,Body.Yaw_Target) , 1.0f)*REAL_K[0][2]  +(Body.Yaw_Speed_Target           -d_phi      )*REAL_K[0][3]
					  	+(0        -theta_ll                                   )*REAL_K[0][4]  +(0                               -d_theta_ll )*REAL_K[0][5]
						  +(0        -theta_b                                    )*REAL_K[0][8]  +(0                               -d_theta_b  )*REAL_K[0][9];
		
		*T_wr =   +(0        -s                                          )*REAL_K[1][0]  +Max_Output(Body.x_speed_t-d_s      ,     1.5f)*REAL_K[1][1] 
	            +Max_Output(Find_Min_RADIAN(phi,Body.Yaw_Target) , 1.0f)*REAL_K[1][2]  +(Body.Yaw_Speed_Target           -d_phi      )*REAL_K[1][3]
							+(0        -theta_lr                                   )*REAL_K[1][6]  +(0                               -d_theta_lr )*REAL_K[1][7]
						  +(0        -theta_b                                    )*REAL_K[1][8]  +(0                               -d_theta_b  )*REAL_K[1][9];
		
		*T_bl =   +(0        -s                                          )*REAL_K[2][0]  +Max_Output(Body.x_speed_t-d_s      ,     1.5f)*REAL_K[2][1] 
	            +Max_Output(Find_Min_RADIAN(phi,Body.Yaw_Target) , 1.0f)*REAL_K[2][2]  +(Body.Yaw_Speed_Target           -d_phi      )*REAL_K[2][3]
				  		+(0        -theta_ll                                   )*REAL_K[2][4]  +(0                               -d_theta_ll )*REAL_K[2][5]
						  +(0        -theta_b                                    )*REAL_K[2][8]  +(0                               -d_theta_b  )*REAL_K[2][9];
		
		*T_br =   +(0        -s                                          )*REAL_K[3][0]  +Max_Output(Body.x_speed_t-d_s      ,     1.5f)*REAL_K[3][1] 
	            +Max_Output(Find_Min_RADIAN(phi,Body.Yaw_Target) , 1.0f)*REAL_K[3][2]  +(Body.Yaw_Speed_Target           -d_phi      )*REAL_K[3][3]
							+(0        -theta_lr                                   )*REAL_K[3][6]  +(0                               -d_theta_lr )*REAL_K[3][7]
						  +(0        -theta_b                                    )*REAL_K[3][8]  +(0                               -d_theta_b  )*REAL_K[3][9];
	}
}

void Fitting_K_Calc(float L_l,float L_r)
{
	REAL_K[0][0] = AB_K[0][0] + AB_K[0][1]*L_l + AB_K[0][2]*L_r + AB_K[0][3]*(L_l*L_l) + AB_K[0][4]*L_l*L_r + AB_K[0][5]*(L_r*L_r);
	REAL_K[0][1] = AB_K[1][0] + AB_K[1][1]*L_l + AB_K[1][2]*L_r + AB_K[1][3]*(L_l*L_l) + AB_K[1][4]*L_l*L_r + AB_K[1][5]*(L_r*L_r);
	REAL_K[0][2] = AB_K[2][0] + AB_K[2][1]*L_l + AB_K[2][2]*L_r + AB_K[2][3]*(L_l*L_l) + AB_K[2][4]*L_l*L_r + AB_K[2][5]*(L_r*L_r);
	REAL_K[0][3] = AB_K[3][0] + AB_K[3][1]*L_l + AB_K[3][2]*L_r + AB_K[3][3]*(L_l*L_l) + AB_K[3][4]*L_l*L_r + AB_K[3][5]*(L_r*L_r);
	REAL_K[0][4] = AB_K[4][0] + AB_K[4][1]*L_l + AB_K[4][2]*L_r + AB_K[4][3]*(L_l*L_l) + AB_K[4][4]*L_l*L_r + AB_K[4][5]*(L_r*L_r);
	REAL_K[0][5] = AB_K[5][0] + AB_K[5][1]*L_l + AB_K[5][2]*L_r + AB_K[5][3]*(L_l*L_l) + AB_K[5][4]*L_l*L_r + AB_K[5][5]*(L_r*L_r);
	REAL_K[0][8] = AB_K[8][0] + AB_K[8][1]*L_l + AB_K[8][2]*L_r + AB_K[8][3]*(L_l*L_l) + AB_K[8][4]*L_l*L_r + AB_K[8][5]*(L_r*L_r);
	REAL_K[0][9] = AB_K[9][0] + AB_K[9][1]*L_l + AB_K[9][2]*L_r + AB_K[9][3]*(L_l*L_l) + AB_K[9][4]*L_l*L_r + AB_K[9][5]*(L_r*L_r);
	
	REAL_K[1][0] = AB_K[10][0] + AB_K[10][1]*L_l + AB_K[10][2]*L_r + AB_K[10][3]*(L_l*L_l) + AB_K[10][4]*L_l*L_r + AB_K[10][5]*(L_r*L_r);
	REAL_K[1][1] = AB_K[11][0] + AB_K[11][1]*L_l + AB_K[11][2]*L_r + AB_K[11][3]*(L_l*L_l) + AB_K[11][4]*L_l*L_r + AB_K[11][5]*(L_r*L_r);
	REAL_K[1][2] = AB_K[12][0] + AB_K[12][1]*L_l + AB_K[12][2]*L_r + AB_K[12][3]*(L_l*L_l) + AB_K[12][4]*L_l*L_r + AB_K[12][5]*(L_r*L_r);
	REAL_K[1][3] = AB_K[13][0] + AB_K[13][1]*L_l + AB_K[13][2]*L_r + AB_K[13][3]*(L_l*L_l) + AB_K[13][4]*L_l*L_r + AB_K[13][5]*(L_r*L_r);
	REAL_K[1][6] = AB_K[16][0] + AB_K[16][1]*L_l + AB_K[16][2]*L_r + AB_K[16][3]*(L_l*L_l) + AB_K[16][4]*L_l*L_r + AB_K[16][5]*(L_r*L_r);
	REAL_K[1][7] = AB_K[17][0] + AB_K[17][1]*L_l + AB_K[17][2]*L_r + AB_K[17][3]*(L_l*L_l) + AB_K[17][4]*L_l*L_r + AB_K[17][5]*(L_r*L_r);
	REAL_K[1][8] = AB_K[18][0] + AB_K[18][1]*L_l + AB_K[18][2]*L_r + AB_K[18][3]*(L_l*L_l) + AB_K[18][4]*L_l*L_r + AB_K[18][5]*(L_r*L_r);
	REAL_K[1][9] = AB_K[19][0] + AB_K[19][1]*L_l + AB_K[19][2]*L_r + AB_K[19][3]*(L_l*L_l) + AB_K[19][4]*L_l*L_r + AB_K[19][5]*(L_r*L_r);
	
	REAL_K[2][0] = AB_K[20][0] + AB_K[20][1]*L_l + AB_K[20][2]*L_r + AB_K[20][3]*(L_l*L_l) + AB_K[20][4]*L_l*L_r + AB_K[20][5]*(L_r*L_r);
	REAL_K[2][1] = AB_K[21][0] + AB_K[21][1]*L_l + AB_K[21][2]*L_r + AB_K[21][3]*(L_l*L_l) + AB_K[21][4]*L_l*L_r + AB_K[21][5]*(L_r*L_r);
	REAL_K[2][2] = AB_K[22][0] + AB_K[22][1]*L_l + AB_K[22][2]*L_r + AB_K[22][3]*(L_l*L_l) + AB_K[22][4]*L_l*L_r + AB_K[22][5]*(L_r*L_r);
	REAL_K[2][3] = AB_K[23][0] + AB_K[23][1]*L_l + AB_K[23][2]*L_r + AB_K[23][3]*(L_l*L_l) + AB_K[23][4]*L_l*L_r + AB_K[23][5]*(L_r*L_r);
	REAL_K[2][4] = AB_K[24][0] + AB_K[24][1]*L_l + AB_K[24][2]*L_r + AB_K[24][3]*(L_l*L_l) + AB_K[24][4]*L_l*L_r + AB_K[24][5]*(L_r*L_r);
	REAL_K[2][5] = AB_K[25][0] + AB_K[25][1]*L_l + AB_K[25][2]*L_r + AB_K[25][3]*(L_l*L_l) + AB_K[25][4]*L_l*L_r + AB_K[25][5]*(L_r*L_r);
	REAL_K[2][8] = AB_K[28][0] + AB_K[28][1]*L_l + AB_K[28][2]*L_r + AB_K[28][3]*(L_l*L_l) + AB_K[28][4]*L_l*L_r + AB_K[28][5]*(L_r*L_r);
	REAL_K[2][9] = AB_K[29][0] + AB_K[29][1]*L_l + AB_K[29][2]*L_r + AB_K[29][3]*(L_l*L_l) + AB_K[29][4]*L_l*L_r + AB_K[29][5]*(L_r*L_r);
	
	REAL_K[3][0] = AB_K[30][0] + AB_K[30][1]*L_l + AB_K[30][2]*L_r + AB_K[30][3]*(L_l*L_l) + AB_K[30][4]*L_l*L_r + AB_K[30][5]*(L_r*L_r);
	REAL_K[3][1] = AB_K[31][0] + AB_K[31][1]*L_l + AB_K[31][2]*L_r + AB_K[31][3]*(L_l*L_l) + AB_K[31][4]*L_l*L_r + AB_K[31][5]*(L_r*L_r);
	REAL_K[3][2] = AB_K[32][0] + AB_K[32][1]*L_l + AB_K[32][2]*L_r + AB_K[32][3]*(L_l*L_l) + AB_K[32][4]*L_l*L_r + AB_K[32][5]*(L_r*L_r);
	REAL_K[3][3] = AB_K[33][0] + AB_K[33][1]*L_l + AB_K[33][2]*L_r + AB_K[33][3]*(L_l*L_l) + AB_K[33][4]*L_l*L_r + AB_K[33][5]*(L_r*L_r);
	REAL_K[3][6] = AB_K[36][0] + AB_K[36][1]*L_l + AB_K[36][2]*L_r + AB_K[36][3]*(L_l*L_l) + AB_K[36][4]*L_l*L_r + AB_K[36][5]*(L_r*L_r);
	REAL_K[3][7] = AB_K[37][0] + AB_K[37][1]*L_l + AB_K[37][2]*L_r + AB_K[37][3]*(L_l*L_l) + AB_K[37][4]*L_l*L_r + AB_K[37][5]*(L_r*L_r);
	REAL_K[3][8] = AB_K[38][0] + AB_K[38][1]*L_l + AB_K[38][2]*L_r + AB_K[38][3]*(L_l*L_l) + AB_K[38][4]*L_l*L_r + AB_K[38][5]*(L_r*L_r);
	REAL_K[3][9] = AB_K[39][0] + AB_K[39][1]*L_l + AB_K[39][2]*L_r + AB_K[39][3]*(L_l*L_l) + AB_K[39][4]*L_l*L_r + AB_K[39][5]*(L_r*L_r);
}




