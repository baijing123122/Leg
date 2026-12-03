#include "LQR.h"

float K[2][4];
float setpoint[4] = {0};  // 期望状态 [x, v, theta, omega]

void LQR_Init(void)
{
	float temp[4] = {-1.2247 ,  -3.4885 ,  10.1669  ,  2.9365};
	
	for (uint8_t i = 0 ;i < 4 ; i++ )
	{
		K[0][i] = temp[i];
		K[1][i] = -temp[i];
	}	
}

void LQR_SetPoint(float x, float v, float theta, float omega)
{

    setpoint[0] = x;
    setpoint[1] = v;
    setpoint[2] = theta;
    setpoint[3] = omega;
}

float error[4];  // 状态误差向量
float torque[2]; // 输出力矩 [左轮, 右轮]
float current[2];// 控制电流 [左轮, 右轮]

void LQR_Caluate(wheel_status_t *wheel_status_L,wheel_status_t *wheel_status_R ,chassis_status_t *Chassis_Status)
{
	
	/*
		
	陀螺仪 左轮 右轮		
	  负    负   正
	  正    正   负
	
	*/
	
	  error[0] = Chassis_Status->current_x - setpoint[0];      // 位置误差
    error[1] = Chassis_Status->current_v - setpoint[1];      // 速度误差
    error[2] = (Chassis_Status->current_theta[0] - setpoint[2]) / 180.0f * PI;  // 角度误差（弧度）
    error[3] = Chassis_Status->current_omega_Pitch[0] - setpoint[3];  // 角速度误差（rad/s）
	
	  error[0] = 0; 
//	error[1] = 0;
	
	torque[0] = 0;
    for(int i = 0; i < 4; i++) 
	{
        torque[0] += K[0][i] * error[i];
    }
    
    // 右轮力矩
    torque[1] = 0;
    for(int i = 0; i < 4; i++) 
	{
        torque[1] += K[1][i] * error[i];
    }
	 
	// LQR算出的是力矩，电机需要的是电流值
	
	//	电机的转矩电流值 iq，int16_t 类型，范围-2048~2048，对应MF电机实际转矩电流范围
	//	-16.5A~16.5A
	
	//  扭矩常数 0.32f N.m/A 
	//  REAL_TO_CONTROL 2048.0f/16.5f                                                                  
	
	current[0] = torque[0] / Torque_Constant * REAL_TO_CONTROL ;
										/* 力矩转换成实际电流  */		
	current[1] = torque[1] / Torque_Constant * REAL_TO_CONTROL ;
								  			/*     实际电流转换成控制电流     */
}	

