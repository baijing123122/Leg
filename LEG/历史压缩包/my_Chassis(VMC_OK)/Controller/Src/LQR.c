#include "LQR.h"

float K[4][10];
float setpoint[10] = {0};  // 期望状态 [x, v, theta, omega]
float target_setpoint[10] = {0};  // 期望状态 [x, v, theta, omega]


void LQR_Init(void)
{
	
	//轮毂电机
	
	              //车身水平位移，车身水平速度，Yaw,      d_Yaw,  左腿倾斜角（取负）,左腿倾斜角速度（取负）右腿倾斜角,右腿倾斜角速度, Pitch,    d_Pitch
	float K_Tw_l[10] = {-3.2185,  -19.004,   -67.473,  -8.4155,  -63.605,            -7.6239,             -10.867,  -1.8992,     -79.881,  -4.9484};
	float K_Tw_r[10] = {-3.2185,  -19.004,    67.473,   8.4155,  -10.867,            -1.8992,             -63.605,  -7.6239,     -79.881,  -4.9484};
	
	//关节电机
			         //车身水平位移，车身水平速度，Yaw,      d_Yaw,  左腿倾斜角（取负）,左腿倾斜角速度（取负）右腿倾斜角,右腿倾斜角速度, Pitch,    d_Pitch
	float K_Tb_l[10] = {1.5642,  9.2395,    -78.903,   -9.4637,   50.74,            5.1335,             -11.784,  -0.21473,      -149.11,  -6.7526};
	float K_Tb_r[10] = {1.5642,  9.2395,     78.903,    9.4637,  -11.784,          -0.21473,             50.74,    5.1335,       -149.11,  -6.7526};
			
	for (uint8_t i = 0; i < 10; i++) 
	{
        K[0][i] = K_Tw_l[i];   // 左轮
        K[1][i] = K_Tw_r[i];   // 右轮
        K[2][i] = K_Tb_l[i];   // 左关节
        K[3][i] = K_Tb_r[i];   // 右关节
    }
}




void LQR_SetPoint(float x, float v, float Yaw, float d_Yaw,float L_theta, float L_d_theta, float R_theta, float R_d_theta, float Pitch, float d_Pitch)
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
	
	error[0] = C_S->x          - setpoint[0];      //车身水平位移
	error[1] = C_S->v          - setpoint[1];      //车身水平速度
	error[2] = C_S->Yaw[0]     - setpoint[2];      //Yaw
	error[3] = C_S->d_Yaw[0]   - setpoint[3];      //d_Yaw
	error[4] = V_L->theta      - setpoint[4];      //左腿倾斜角
	error[5] = V_L->d_theta    - setpoint[5];      //左腿倾斜角速度
	error[6] = V_R->theta      - setpoint[6];      //右腿倾斜角
	error[7] = V_R->d_theta    - setpoint[7];      //右腿倾斜角速度
	error[8] = C_S->Pitch[0]   - setpoint[8];      //Pitch
	error[9] = C_S->d_Pitch[0] - setpoint[9];      //d_Pitch
	
	torque[0] = error[0] * K[0][0] + error[1] * K[0][1] + error[2] * K[0][2] + error[3] * K[0][3]
						+ error[4] * K[0][4] + error[5] * K[0][5] 
						+ error[8] * K[0][8] + error[9] * K[0][9]; //左轮 

	torque[1] = error[0] * K[1][0] + error[1] * K[1][1] + error[2] * K[1][2] + error[3] * K[1][3]
						+ error[6] * K[1][6] + error[7] * K[1][7] 
						+ error[8] * K[1][8] + error[9] * K[1][9]; //右轮 
	
	torque[2] = error[0] * K[2][0] + error[1] * K[2][1] + error[2] * K[2][2] + error[3] * K[2][3]
						+ error[4] * K[2][4] + error[5] * K[2][5] 
						+ error[8] * K[2][8] + error[9] * K[2][9]; //左关节 
	
	torque[3] = error[0] * K[3][0] + error[1] * K[3][1] + error[2] * K[3][2] + error[3] * K[3][3]
						+ error[6] * K[3][6] + error[7] * K[3][7] 
						+ error[8] * K[3][8] + error[9] * K[3][9]; //右关节
		
	current[0] = -torque[0] / Torque_Constant * REAL_TO_CONTROL ; 
	
	current[1] =  torque[1] / Torque_Constant * REAL_TO_CONTROL ; 	
	 
	// LQR算出的是力矩，电机需要的是电流值
	
	//	电机的转矩电流值 iq，int16_t 类型，范围-2048~2048，对应MF电机实际转矩电流范围
	//	-16.5A~16.5A
				
//	current[0] = torque[0] / Torque_Constant * REAL_TO_CONTROL ;
//										/* 力矩转换成实际电流  */		
//	current[1] = torque[1] / Torque_Constant * REAL_TO_CONTROL ;
//								  			/*     实际电流转换成控制电流     */
}	

