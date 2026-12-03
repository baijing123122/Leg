#include "LQR.h"

float STATIC_K[4][10];
float REAL_K[4][10];
float setpoint[10] = {0};  // 期望状态 [x, v, theta, omega]
float target_setpoint[10] = {0};  // 期望状态 [x, v, theta, omega]

LEG_CONTROL_t LEG_CONTROL;

/*******************************************************************************************************
定腿长
********************************************************************************************************/
float STATIC_K[4][10] = 
{			
	
-0.70311,  -3.3251,  -7.9934,  -2.7317,  -11.652,  -1.3653,  -6.8398,  -0.63639,  -11.817,  -2.0217,
     -0.70311,  -3.3251,  7.9934,  2.7317,  -6.8398,  -0.63639,  -11.652,  -1.3653,  -11.817,  -2.0217,
     1.3019,  6.047,  -13.436,  -4.2455,  21.752,  2.059,  -3.5457,  0.25955,  -21.012,  -2.1013,
     1.3019,  6.047,  13.436,  4.2455,  -3.5457,  0.25955,  21.752,  2.059,  -21.012,  -2.1013,
	
	
//	 -0.99661,  -4.8226,  -9.9871,  -3.1002,  -15.441,  -2.0354,  -6.961,  -0.73996,  -14.112,  -2.2878
//	 -0.99661,  -4.8226,  9.9871,  3.1002,  -6.961,  -0.73996,  -15.441,  -2.0354,  -14.112,  -2.2878
//	 1.0895,  5.2187,  -14.169,  -4.3365,  23.02,  2.6268,  -5.8959,  -0.03405,  -25.831,  -3.0092
//	 1.0895,  5.2187,  14.169,  4.3365,  -5.8959,  -0.03405,  23.02,  2.6268,  -25.831,  -3.0092


};
	
/*
		 
左轮     x,      v,      Yaw,   d_Yaw,    L_theta, L_d_theta, R_theta, R_d_theta, Pitch, d_Pitch
右轮    
左髋关节 
右髋关节 
*/
		 
/*******************************************************************************************************
变腿长
********************************************************************************************************/
//定义拟合增益矩阵
float Original_K[40][6] = 
	
{ 
-0.93155,  -2.0497,  3.6444,  3.1028,  -1.2658,  -5.9797,
     -6.1152,  -5.5958,  24.492,  13.209,  -15.35,  -36.199,
     -15.18,  10.522,  4.606,  -17.912,  0.13129,  -10.995,
     -4.3965,  2.0629,  1.8547,  -3.2323,  0.81799,  -3.9413,
     -5.6317,  -46.459,  3.6488,  -18.924,  15.448,  -8.6194,
     -1.0048,  -4.6723,  1.4818,  -9.3859,  3.6004,  -3.3849,
     -0.25608,  -4.8466,  -23.057,  11.73,  7.5728,  -34.864,
     -0.089698,  -0.75871,  -0.16034,  2.1382,  -0.86166,  -9.3793,
     -9.0748,  0.88227,  1.185,  12.113,  -2.7797,  0.20155,
     -1.7473,  -0.43635,  0.85013,  2.6714,  -0.5188,  -0.99498,
     -0.93155,  3.6444,  -2.0497,  -5.9797,  -1.2658,  3.1028,
     -6.1152,  24.492,  -5.5958,  -36.199,  -15.35,  13.209,
     15.18,  -4.606,  -10.522,  10.995,  -0.13129,  17.912,
     4.3965,  -1.8547,  -2.0629,  3.9413,  -0.81799,  3.2323,
     -0.25608,  -23.057,  -4.8466,  -34.864,  7.5728,  11.73,
     -0.089698,  -0.16034,  -0.75871,  -9.3793,  -0.86166,  2.1382,
     -5.6317,  3.6488,  -46.459,  -8.6194,  15.448,  -18.924,
     -1.0048,  1.4818,  -4.6723,  -3.3849,  3.6004,  -9.3859,
     -9.0748,  1.185,  0.88227,  0.20155,  -2.7797,  12.113,
     -1.7473,  0.85013,  -0.43635,  -0.99498,  -0.5188,  2.6714,
     0.72715,  7.3882,  -3.2087,  -15.029,  2.8444,  1.7618,
     5.6043,  30.541,  -25.132,  -72.225,  26.802,  18.592,
     -15.95,  -35.258,  0.45053,  69.772,  0.043361,  -3.1901,
     -4.6249,  -7.6766,  0.18517,  14.697,  -1.4013,  -0.83514,
     16.827,  47.47,  -1.9735,  1.782,  3.2606,  2.1981,
     2.7865,  0.89343,  -0.98751,  10.098,  -1.7496,  1.2892,
     -1.4475,  18.289,  -15.132,  -44.419,  -5.7198,  -28.976,
     -0.19592,  3.7296,  1.8025,  -9.7114,  2.8837,  -8.6127,
     -7.2147,  -0.68316,  -2.6682,  -32.4,  5.2438,  4.251,
     -1.2797,  2.1055,  -0.61518,  -8.5381,  0.88498,  0.71944,
     0.72715,  -3.2087,  7.3882,  1.7618,  2.8444,  -15.029,
     5.6043,  -25.132,  30.541,  18.592,  26.802,  -72.225,
     15.95,  -0.45053,  35.258,  3.1901,  -0.043361,  -69.772,
     4.6249,  -0.18517,  7.6766,  0.83514,  1.4013,  -14.697,
     -1.4475,  -15.132,  18.289,  -28.976,  -5.7198,  -44.419,
     -0.19592,  1.8025,  3.7296,  -8.6127,  2.8837,  -9.7114,
     16.827,  -1.9735,  47.47,  2.1981,  3.2606,  1.782,
     2.7865,  -0.98751,  0.89343,  1.2892,  -1.7496,  10.098,
     -7.2147,  -2.6682,  -0.68316,  4.251,  5.2438,  -32.4,
     -1.2797,  -0.61518,  2.1055,  0.71944,  0.88498,  -8.5381
};


//将左右腿长拟合进式子，算出实时的K值		 
void Original_To_Real_K(float L_l,float L_r)
{
	REAL_K[0][0] = Original_K[0][0] + Original_K[0][1]*L_l + Original_K[0][2]*L_r + Original_K[0][3]*(L_l*L_l) + Original_K[0][4]*L_l*L_r + Original_K[0][5]*(L_r*L_r);
	REAL_K[0][1] = Original_K[1][0] + Original_K[1][1]*L_l + Original_K[1][2]*L_r + Original_K[1][3]*(L_l*L_l) + Original_K[1][4]*L_l*L_r + Original_K[1][5]*(L_r*L_r);
	REAL_K[0][2] = Original_K[2][0] + Original_K[2][1]*L_l + Original_K[2][2]*L_r + Original_K[2][3]*(L_l*L_l) + Original_K[2][4]*L_l*L_r + Original_K[2][5]*(L_r*L_r);
	REAL_K[0][3] = Original_K[3][0] + Original_K[3][1]*L_l + Original_K[3][2]*L_r + Original_K[3][3]*(L_l*L_l) + Original_K[3][4]*L_l*L_r + Original_K[3][5]*(L_r*L_r);
	REAL_K[0][4] = Original_K[4][0] + Original_K[4][1]*L_l + Original_K[4][2]*L_r + Original_K[4][3]*(L_l*L_l) + Original_K[4][4]*L_l*L_r + Original_K[4][5]*(L_r*L_r);
	REAL_K[0][5] = Original_K[5][0] + Original_K[5][1]*L_l + Original_K[5][2]*L_r + Original_K[5][3]*(L_l*L_l) + Original_K[5][4]*L_l*L_r + Original_K[5][5]*(L_r*L_r);
	REAL_K[0][8] = Original_K[8][0] + Original_K[8][1]*L_l + Original_K[8][2]*L_r + Original_K[8][3]*(L_l*L_l) + Original_K[8][4]*L_l*L_r + Original_K[8][5]*(L_r*L_r);
	REAL_K[0][9] = Original_K[9][0] + Original_K[9][1]*L_l + Original_K[9][2]*L_r + Original_K[9][3]*(L_l*L_l) + Original_K[9][4]*L_l*L_r + Original_K[9][5]*(L_r*L_r);
	
	REAL_K[1][0] = Original_K[10][0] + Original_K[10][1]*L_l + Original_K[10][2]*L_r + Original_K[10][3]*(L_l*L_l) + Original_K[10][4]*L_l*L_r + Original_K[10][5]*(L_r*L_r);
	REAL_K[1][1] = Original_K[11][0] + Original_K[11][1]*L_l + Original_K[11][2]*L_r + Original_K[11][3]*(L_l*L_l) + Original_K[11][4]*L_l*L_r + Original_K[11][5]*(L_r*L_r);
	REAL_K[1][2] = Original_K[12][0] + Original_K[12][1]*L_l + Original_K[12][2]*L_r + Original_K[12][3]*(L_l*L_l) + Original_K[12][4]*L_l*L_r + Original_K[12][5]*(L_r*L_r);
	REAL_K[1][3] = Original_K[13][0] + Original_K[13][1]*L_l + Original_K[13][2]*L_r + Original_K[13][3]*(L_l*L_l) + Original_K[13][4]*L_l*L_r + Original_K[13][5]*(L_r*L_r);
	REAL_K[1][6] = Original_K[16][0] + Original_K[16][1]*L_l + Original_K[16][2]*L_r + Original_K[16][3]*(L_l*L_l) + Original_K[16][4]*L_l*L_r + Original_K[16][5]*(L_r*L_r);
	REAL_K[1][7] = Original_K[17][0] + Original_K[17][1]*L_l + Original_K[17][2]*L_r + Original_K[17][3]*(L_l*L_l) + Original_K[17][4]*L_l*L_r + Original_K[17][5]*(L_r*L_r);
	REAL_K[1][8] = Original_K[18][0] + Original_K[18][1]*L_l + Original_K[18][2]*L_r + Original_K[18][3]*(L_l*L_l) + Original_K[18][4]*L_l*L_r + Original_K[18][5]*(L_r*L_r);
	REAL_K[1][9] = Original_K[19][0] + Original_K[19][1]*L_l + Original_K[19][2]*L_r + Original_K[19][3]*(L_l*L_l) + Original_K[19][4]*L_l*L_r + Original_K[19][5]*(L_r*L_r);
	
	REAL_K[2][0] = Original_K[20][0] + Original_K[20][1]*L_l + Original_K[20][2]*L_r + Original_K[20][3]*(L_l*L_l) + Original_K[20][4]*L_l*L_r + Original_K[20][5]*(L_r*L_r);
	REAL_K[2][1] = Original_K[21][0] + Original_K[21][1]*L_l + Original_K[21][2]*L_r + Original_K[21][3]*(L_l*L_l) + Original_K[21][4]*L_l*L_r + Original_K[21][5]*(L_r*L_r);
	REAL_K[2][2] = Original_K[22][0] + Original_K[22][1]*L_l + Original_K[22][2]*L_r + Original_K[22][3]*(L_l*L_l) + Original_K[22][4]*L_l*L_r + Original_K[22][5]*(L_r*L_r);
	REAL_K[2][3] = Original_K[23][0] + Original_K[23][1]*L_l + Original_K[23][2]*L_r + Original_K[23][3]*(L_l*L_l) + Original_K[23][4]*L_l*L_r + Original_K[23][5]*(L_r*L_r);
	REAL_K[2][4] = Original_K[24][0] + Original_K[24][1]*L_l + Original_K[24][2]*L_r + Original_K[24][3]*(L_l*L_l) + Original_K[24][4]*L_l*L_r + Original_K[24][5]*(L_r*L_r);
	REAL_K[2][5] = Original_K[25][0] + Original_K[25][1]*L_l + Original_K[25][2]*L_r + Original_K[25][3]*(L_l*L_l) + Original_K[25][4]*L_l*L_r + Original_K[25][5]*(L_r*L_r);
	REAL_K[2][8] = Original_K[28][0] + Original_K[28][1]*L_l + Original_K[28][2]*L_r + Original_K[28][3]*(L_l*L_l) + Original_K[28][4]*L_l*L_r + Original_K[28][5]*(L_r*L_r);
	REAL_K[2][9] = Original_K[29][0] + Original_K[29][1]*L_l + Original_K[29][2]*L_r + Original_K[29][3]*(L_l*L_l) + Original_K[29][4]*L_l*L_r + Original_K[29][5]*(L_r*L_r);
	
	REAL_K[3][0] = Original_K[30][0] + Original_K[30][1]*L_l + Original_K[30][2]*L_r + Original_K[30][3]*(L_l*L_l) + Original_K[30][4]*L_l*L_r + Original_K[30][5]*(L_r*L_r);
	REAL_K[3][1] = Original_K[31][0] + Original_K[31][1]*L_l + Original_K[31][2]*L_r + Original_K[31][3]*(L_l*L_l) + Original_K[31][4]*L_l*L_r + Original_K[31][5]*(L_r*L_r);
	REAL_K[3][2] = Original_K[32][0] + Original_K[32][1]*L_l + Original_K[32][2]*L_r + Original_K[32][3]*(L_l*L_l) + Original_K[32][4]*L_l*L_r + Original_K[32][5]*(L_r*L_r);
	REAL_K[3][3] = Original_K[33][0] + Original_K[33][1]*L_l + Original_K[33][2]*L_r + Original_K[33][3]*(L_l*L_l) + Original_K[33][4]*L_l*L_r + Original_K[33][5]*(L_r*L_r);
	REAL_K[3][6] = Original_K[36][0] + Original_K[36][1]*L_l + Original_K[36][2]*L_r + Original_K[36][3]*(L_l*L_l) + Original_K[36][4]*L_l*L_r + Original_K[36][5]*(L_r*L_r);
	REAL_K[3][7] = Original_K[37][0] + Original_K[37][1]*L_l + Original_K[37][2]*L_r + Original_K[37][3]*(L_l*L_l) + Original_K[37][4]*L_l*L_r + Original_K[37][5]*(L_r*L_r);
	REAL_K[3][8] = Original_K[38][0] + Original_K[38][1]*L_l + Original_K[38][2]*L_r + Original_K[38][3]*(L_l*L_l) + Original_K[38][4]*L_l*L_r + Original_K[38][5]*(L_r*L_r);
	REAL_K[3][9] = Original_K[39][0] + Original_K[39][1]*L_l + Original_K[39][2]*L_r + Original_K[39][3]*(L_l*L_l) + Original_K[39][4]*L_l*L_r + Original_K[39][5]*(L_r*L_r);
}

void LQR_Set_Target(float x, float v, float Yaw, float d_Yaw,float L_theta, float L_d_theta, float R_theta, float R_d_theta, float Pitch, float d_Pitch)
{
    setpoint[0] = x;
    setpoint[1] = v;
    setpoint[2] = Yaw;
    setpoint[3] = d_Yaw;
    setpoint[4] = L_theta;
    setpoint[5] = L_d_theta;
    setpoint[6] = R_theta;
    setpoint[7] = R_d_theta;
    setpoint[8] = Pitch;
    setpoint[9] = d_Pitch;
	
}


float error[10];  // 状态误差向量
//车身水平位移，车身水平速度，Yaw,d_Yaw,左腿倾斜角（取负）,左腿倾斜角速度（取负）
//右腿倾斜角,右腿倾斜角速度,Pitch,d_Pitch
float torque[4]; // 输出力矩 [左轮, 右轮]
float current[4];// 控制电流 [左轮, 右轮]

void LQR_Caluate(Chassis_Status_t *C_S ,Virtual_Leg_t *V_L , Virtual_Leg_t *V_R ,LEG_CONTROL_t LEG_CONTROL)
{	
			
	error[0] = setpoint[0] - C_S->x;          //车身水平位移
	error[1] = setpoint[1] - C_S->d_x;        //车身水平速度
	error[2] = Find_Min_RADIAN(C_S->Yaw,setpoint[2]);
	error[3] = setpoint[3] - C_S->d_Yaw;      //d_Yaw
	error[4] = setpoint[4] - (-V_L->theta);  //左腿倾斜角
	error[5] = setpoint[5] - (-V_L->d_theta); //左腿倾斜角速度
	error[6] = setpoint[6] - (V_R->theta);    //右腿倾斜角
	error[7] = setpoint[7] - (V_R->d_theta);  //右腿倾斜角速度
	error[8] = setpoint[8] - C_S->Pitch;      //Pitch
	error[9] = setpoint[9] - C_S->d_Pitch;    //d_Pitch	
	
//	error[4] = Max_Output(setpoint[4] - (-V_L->theta),Theta_L_MAX);  //左腿倾斜角
//	error[6] = Max_Output(setpoint[6] - (V_R->theta),Theta_R_MAX);    //右腿倾斜角
//	error[8] = Max_Output(setpoint[8] - C_S->Pitch,Theta_B_MAX);      //Pitch

//  error[0] = 0;
//	error[1] = 0;
//	error[2] = 0;
//	error[3] = 0;
//	error[4] = 0;   //左腿倾斜角
//	error[5] = 0; //左腿倾斜角速度
//	error[6] = 0;    //右腿倾斜角
//	error[7] = 0;  //右腿倾斜角速度
//	error[8] = 0;      //Pitch
//  error[9] = 0;    //d_Pitch
		
	if (LEG_CONTROL == STATIC)
{
	

		torque[0] = error[0] * STATIC_K[0][0] + error[1] * STATIC_K[0][1] 
							+ error[2] * STATIC_K[0][2] + error[3] * STATIC_K[0][3]
							+ error[4] * STATIC_K[0][4] + error[5] * STATIC_K[0][5] 
							+ error[6] * STATIC_K[0][6] + error[5] * STATIC_K[0][7] 
							+ error[8] * STATIC_K[0][8] + error[9] * STATIC_K[0][9]; //左轮 

		torque[1] = error[0] * STATIC_K[1][0] + error[1] * STATIC_K[1][1] 
							+ error[2] * STATIC_K[1][2] + error[3] * STATIC_K[1][3]
							+ error[4] * STATIC_K[1][4] + error[5] * STATIC_K[1][5]
							+ error[6] * STATIC_K[1][6] + error[7] * STATIC_K[1][7] 
							+ error[8] * STATIC_K[1][8] + error[9] * STATIC_K[1][9]; //右轮 
	
		torque[2] = error[0] * STATIC_K[2][0] + error[1] * STATIC_K[2][1] 
							+ error[2] * STATIC_K[2][2] + error[3] * STATIC_K[2][3]
							+ error[4] * STATIC_K[2][4] + error[5] * STATIC_K[2][5] 
							+ error[6] * STATIC_K[2][6] + error[7] * STATIC_K[2][7] 
							+ error[8] * STATIC_K[2][8] + error[9] * STATIC_K[2][9]; //左关节 
	
		torque[3] = error[0] * STATIC_K[3][0] + error[1] * STATIC_K[3][1]  
							+	error[2] * STATIC_K[3][2] + error[3] * STATIC_K[3][3]
							+	error[4] * STATIC_K[3][4] + error[3] * STATIC_K[3][5]
							+ error[6] * STATIC_K[3][6] + error[7] * STATIC_K[3][7] 
							+ error[8] * STATIC_K[3][8] + error[9] * STATIC_K[3][9]; //右关


}
	
	else 
{
	torque[0] = error[0] * REAL_K[0][0] + error[1] * REAL_K[0][1] 
						+ error[2] * REAL_K[0][2] + error[3] * REAL_K[0][3]
						+ error[4] * REAL_K[0][4] + error[5] * REAL_K[0][5] 
						+ error[8] * REAL_K[0][8] + error[9] * REAL_K[0][9]; //左轮 

	torque[1] = error[0] * REAL_K[1][0] + error[1] * REAL_K[1][1] 
						+ error[2] * REAL_K[1][2] + error[3] * REAL_K[1][3]
						+ error[6] * REAL_K[1][6] + error[7] * REAL_K[1][7] 
						+ error[8] * REAL_K[1][8] + error[9] * REAL_K[1][9]; //右轮 
	
	torque[2] = error[0] * REAL_K[2][0] + error[1] * REAL_K[2][1] 
						+ error[2] * REAL_K[2][2] + error[3] * REAL_K[2][3]
						+ error[4] * REAL_K[2][4] + error[5] * REAL_K[2][5] 
						+ error[8] * REAL_K[2][8] + error[9] * REAL_K[2][9]; //左关节 
	
	torque[3] = error[0] * REAL_K[3][0] + error[1] * REAL_K[3][1]  
						+	error[2] * REAL_K[3][2] + error[3] * REAL_K[3][3]
						+ error[6] * REAL_K[3][6] + error[7] * REAL_K[3][7] 
						+ error[8] * REAL_K[3][8] + error[9] * REAL_K[3][9]; //右关节

}
		
	current[0] = torque[0]  / DG_Torque_Constant * REAL_TO_CONTROL ; 
	
	current[1] = torque[1] / DG_Torque_Constant * REAL_TO_CONTROL ; 	
	 
	// LQR算出的是力矩，电机需要的是电流值
	
	//	电机的转矩电流值 iq，int16_t 类型，范围-2048~2048，对应MF电机实际转矩电流范围
	//	-16.5A~16.5A
				
//	current[0] = torque[0] / Torque_Constant * REAL_TO_CONTROL ;
//										/* 力矩转换成实际电流  */		
//	current[1] = torque[1] / Torque_Constant * REAL_TO_CONTROL ;
//								  			/*     实际电流转换成控制电流     */
}	

