#include "LQR.h"

float REAL_K[4][10];
float setpoint[10] = {0};  // 期望状态 [x, v, theta, omega]
float target_setpoint[10] = {0};  // 期望状态 [x, v, theta, omega]


//定义拟合增益矩阵
float Original_K[40][6] = { 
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

void LQR_Caluate(Chassis_Status_t *C_S ,Virtual_Leg_t *V_L , Virtual_Leg_t *V_R)
{
	
	error[0] = setpoint[0] - C_S->x;          //车身水平位移
	error[1] = setpoint[1] - C_S->d_x;        //车身水平速度
	error[2] = setpoint[2] - C_S->Yaw;        //Yaw
	error[3] = setpoint[3] - C_S->d_Yaw;      //d_Yaw
	error[4] = setpoint[4] - (-V_L->theta);   //左腿倾斜角
	error[5] = setpoint[5] - (-V_L->d_theta); //左腿倾斜角速度
	error[6] = setpoint[6] - (V_R->theta);    //右腿倾斜角
	error[7] = setpoint[7] - (V_R->d_theta);  //右腿倾斜角速度
	error[8] = setpoint[8] - C_S->Pitch;      //Pitch
	error[9] = setpoint[9] - C_S->d_Pitch;    //d_Pitch
	
	torque[0] = error[0] * REAL_K[0][0] + error[1] * REAL_K[0][1] + error[2] * REAL_K[0][2] + error[3] * REAL_K[0][3]
						+ error[4] * REAL_K[0][4] + error[5] * REAL_K[0][5] 
						+ error[8] * REAL_K[0][8] + error[9] * REAL_K[0][9]; //左轮 

	torque[1] = error[0] * REAL_K[1][0] + error[1] * REAL_K[1][1] + error[2] * REAL_K[1][2] + error[3] * REAL_K[1][3]
						+ error[6] * REAL_K[1][6] + error[7] * REAL_K[1][7] 
						+ error[8] * REAL_K[1][8] + error[9] * REAL_K[1][9]; //右轮 
	
	torque[2] = error[0] * REAL_K[2][0] + error[1] * REAL_K[2][1] + error[2] * REAL_K[2][2] + error[3] * REAL_K[2][3]
						+ error[4] * REAL_K[2][4] + error[5] * REAL_K[2][5] 
						+ error[8] * REAL_K[2][8] + error[9] * REAL_K[2][9]; //左关节 
	
	torque[3] = error[0] * REAL_K[3][0] + error[1] * REAL_K[3][1] + error[2] * REAL_K[3][2] + error[3] * REAL_K[3][3]
						+ error[6] * REAL_K[3][6] + error[7] * REAL_K[3][7] 
						+ error[8] * REAL_K[3][8] + error[9] * REAL_K[3][9]; //右关节
		
	current[0] = torque[0] /10.0f / DG_Torque_Constant * REAL_TO_CONTROL ; 
	
	current[1] = torque[1] /10.0f/  DG_Torque_Constant * REAL_TO_CONTROL ; 	
	 
	// LQR算出的是力矩，电机需要的是电流值
	
	//	电机的转矩电流值 iq，int16_t 类型，范围-2048~2048，对应MF电机实际转矩电流范围
	//	-16.5A~16.5A
				
//	current[0] = torque[0] / Torque_Constant * REAL_TO_CONTROL ;
//										/* 力矩转换成实际电流  */		
//	current[1] = torque[1] / Torque_Constant * REAL_TO_CONTROL ;
//								  			/*     实际电流转换成控制电流     */
}	

