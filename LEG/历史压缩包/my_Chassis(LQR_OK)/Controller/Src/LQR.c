#include "LQR.h"

float REAL_K[4][10];
float setpoint[10] = {0};  // 期望状态 [x, v, theta, omega]
float target_setpoint[10] = {0};  // 期望状态 [x, v, theta, omega]


//定义拟合增益矩阵
float Original_K[40][6] = { 
    -1.9342,  -4.2148,  5.0737,  5.5997,  -3.8219,  -6.1255,
     -27.294,  -6.9416,  87.257,  61.276,  -122.66,  -75.58,
     -33.714,  2.0289,  2.5179,  2.0743,  0.78264,  -8.1488,
     -6.734,  -0.37799,  0.9595,  1.1784,  0.41828,  -2.0388,
     -52.189,  -135.15,  0.93185,  47.393,  33.331,  3.0855,
     -4.288,  -17.669,  3.6683,  -5.0918,  6.2375,  -4.6094,
     1.841,  -10.577,  -102.43,  27.579,  78.612,  -44.878,
     -0.28898,  -1.1884,  -8.5378,  6.5605,  -3.41,  -6.5871,
     -80.604,  88.923,  -5.6375,  70.889,  -68.134,  86.311,
     -6.6129,  5.2806,  1.3808,  5.6409,  -6.0368,  3.9285,
     -1.9342,  5.0737,  -4.2148,  -6.1255,  -3.8219,  5.5997,
     -27.294,  87.257,  -6.9416,  -75.58,  -122.66,  61.276,
     33.714,  -2.5179,  -2.0289,  8.1488,  -0.78264,  -2.0743,
     6.734,  -0.9595,  0.37799,  2.0388,  -0.41828,  -1.1784,
     1.841,  -102.43,  -10.577,  -44.878,  78.612,  27.579,
     -0.28898,  -8.5378,  -1.1884,  -6.5871,  -3.41,  6.5605,
     -52.189,  0.93185,  -135.15,  3.0855,  33.331,  47.393,
     -4.288,  3.6683,  -17.669,  -4.6094,  6.2375,  -5.0918,
     -80.604,  -5.6375,  88.923,  86.311,  -68.134,  70.889,
     -6.6129,  1.3808,  5.2806,  3.9285,  -6.0368,  5.6409,
     1.8376,  16.014,  -11.561,  -33.689,  13.302,  3.0311,
     28.818,  109.7,  -167.37,  -319.79,  229.36,  96.803,
     -34.846,  -16.258,  2.3312,  26.937,  -2.3009,  -7.9603
     -6.9801,  -1.3983,  0.53205,  2.5931,  -1.0604,  -1.0934,
     177.51,  -54.674,  -11.925,  -184.22,  70.127,  11.283,
     13.247,  7.3939,  -6.6203,  -15.702,  -5.2128,  6.2717,
     2.3528,  32.725,  -129.21,  -84.532,  -92.953,  27.821,
     0.22113,  9.0251,  -3.9042,  -29.266,  16.518,  -25.488,
     -71.845,  -261.32,  -12.315,  34.068,  75.015,  86.877,
     -5.2906,  -12.906,  -2.992,  -4.4389,  7.6219,  7.0348,
     1.8376,  -11.561,  16.014,  3.0311,  13.302,  -33.689,
     28.818,  -167.37,  109.7,  96.803,  229.36,  -319.79,
     34.846,  -2.3312,  16.258,  7.9603,  2.3009,  -26.937,
     6.9801,  -0.53205,  1.3983,  1.0934,  1.0604,  -2.5931,
     2.3528,  -129.21,  32.725,  27.821,  -92.953,  -84.532,
     0.22113,  -3.9042,  9.0251,  -25.488,  16.518,  -29.266,
     177.51,  -11.925,  -54.674,  11.283,  70.127,  -184.22,
     13.247,  -6.6203,  7.3939,  6.2717,  -5.2128,  -15.702,
     -71.845,  -12.315,  -261.32,  86.877,  75.015,  34.068,
     -5.2906,  -2.992,  -12.906,  7.0348,  7.6219,  -4.4389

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

void LQR_Caluate(Chassis_Status_t *C_S ,Virtual_Leg_t *V_L , Virtual_Leg_t *V_R)
{
	
	error[0] = setpoint[0] - C_S->x;          //车身水平位移
	error[1] = setpoint[1] - C_S->v;          //车身水平速度
	error[2] = setpoint[2] - C_S->Yaw;        //Yaw
	error[3] = setpoint[3] - C_S->d_Yaw;      //d_Yaw
	error[4] = setpoint[4] - (-V_L->theta);   //左腿倾斜角
	error[5] = setpoint[5] - (-V_L->d_theta); //左腿倾斜角速度
	error[6] = setpoint[6] - (V_R->theta);      //右腿倾斜角
	error[7] = setpoint[7] - (V_R->d_theta);    //右腿倾斜角速度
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

