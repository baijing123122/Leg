//#include "Power_Task.h"

//power_status_t Power_Status;

//void Power_Init(void)
//{
//	Power_Status.Torque_Current_Coefficient = TorqueCoefficient;
//	Power_Status.k2_t = K2_T;
//	Power_Status.k1 = K1;
//	Power_Status.Static_Current = Constant;
//	Power_Status.Max_Power = MaxP;
//}

//void Power_Task(void)
//{
//}

//void Power_Control(void)
//{
//	Power_Status.Total_Power = 0;
//	Power_Status.Max_Power = MaxP;

//	Power_Status.Original_Power[0] = Motor_A_Pid.Output * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_A_Rpm[0]
//																	+ Power_Status.k1 * Chassis_Status.V_A_Rpm[0] * Chassis_Status.V_A_Rpm[0]
//																	+ Power_Status.k2_t * Motor_A_Pid.Output * Motor_A_Pid.Output +Power_Status.Static_Current;

//	Power_Status.Original_Power[1] = Motor_B_Pid.Output * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_B_Rpm[0]
//																	+ Power_Status.k1 * Chassis_Status.V_B_Rpm[0] * Chassis_Status.V_B_Rpm[0]
//																	+ Power_Status.k2_t * Motor_B_Pid.Output * Motor_B_Pid.Output +Power_Status.Static_Current;

//	Power_Status.Original_Power[2] = Motor_C_Pid.Output * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_C_Rpm[0]
//																	+ Power_Status.k1 * Chassis_Status.V_C_Rpm[0] * Chassis_Status.V_C_Rpm[0]
//																	+ Power_Status.k2_t * Motor_C_Pid.Output * Motor_C_Pid.Output +Power_Status.Static_Current;

//	Power_Status.Original_Power[3] = Motor_D_Pid.Output * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_D_Rpm[0]
//																	+ Power_Status.k1 * Chassis_Status.V_D_Rpm[0] * Chassis_Status.V_D_Rpm[0]
//																	+ Power_Status.k2_t * Motor_D_Pid.Output * Motor_D_Pid.Output +Power_Status.Static_Current;
//	
//	for(uint8_t i=0;i<4;i++)
//	{
//		if(Power_Status.Original_Power[i] >= 0)
//		{
//			Power_Status.Total_Power += Power_Status.Original_Power[i];
//		}
//		else
//		{
//			Power_Status.Max_Power += -Power_Status.Original_Power[i];
//		}
//	}
//		
//	Power_Status.MotorOut[0] = Motor_A_Pid.Output;
//	Power_Status.MotorOut[1] = Motor_B_Pid.Output;
//	Power_Status.MotorOut[2] = Motor_C_Pid.Output;
//	Power_Status.MotorOut[3] = Motor_D_Pid.Output;
//	
//	if(Power_Status.Total_Power > (Power_Status.Max_Power))
//	{
//		Power_Status.Scaling_Factor = (Power_Status.Max_Power) / Power_Status.Total_Power;
//		for(uint8_t i=0;i<4;i++)
//		{
//			if(Power_Status.Original_Power[i] >= 0)
//			{
//				Power_Status.Scaled_Down_Power[i] = Power_Status.Original_Power[i] * Power_Status.Scaling_Factor;
//				Power_Status.QF_A = Power_Status.k2_t;
//				Power_Status.QF_B[i] = Power_Status.Torque_Current_Coefficient * M3508[i].speed_rpm;
//				Power_Status.QF_C[i] = Power_Status.k1 * M3508[i].speed_rpm * M3508[i].speed_rpm + Power_Status.Static_Current - Power_Status.Scaled_Down_Power[i];
//				Power_Status.Quadratic_Formula[i] = Power_Status.QF_B[i] * Power_Status.QF_B[i] - 4 * Power_Status.QF_A * Power_Status.QF_C[i];

//				if(Power_Status.Quadratic_Formula[i] < 0)
//				{
//					continue;
//				}
//				Power_Status.x1[i] = (-Power_Status.QF_B[i] + sqrtf(Power_Status.Quadratic_Formula[i])) / (2 * Power_Status.QF_A);
//				Power_Status.x2[i] = (-Power_Status.QF_B[i] - sqrtf(Power_Status.Quadratic_Formula[i])) / (2 * Power_Status.QF_A);

//				Power_Status.MotorOut[i] = (Power_Status.MotorOut[i]>=0) ? Power_Status.x1[i]:Power_Status.x2[i];
//			}
//		}
//		Power_Status.A_Motor_Out = Power_Status.MotorOut[0];//Motor_A_Pid.Output;
//		Power_Status.B_Motor_Out = Power_Status.MotorOut[1];//Motor_B_Pid.Output;
//		Power_Status.C_Motor_Out = Power_Status.MotorOut[2];//Motor_C_Pid.Output;
//		Power_Status.D_Motor_Out = Power_Status.MotorOut[3];//Motor_D_Pid.Output;
//	}
//	else
//	{
//		Power_Status.A_Motor_Out = Motor_A_Pid.Output;
//		Power_Status.B_Motor_Out = Motor_B_Pid.Output;
//		Power_Status.C_Motor_Out = Motor_C_Pid.Output;
//		Power_Status.D_Motor_Out = Motor_D_Pid.Output;
//	}
///*******************************************************************************************************
//读取功率控制后的功率值
//********************************************************************************************************/	
//	for(uint8_t i=0;i<4;i++)
//	{
//		Power_Status.End_Power[0] = Power_Status.A_Motor_Out * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_A_Rpm[0]
//																		+ Power_Status.k1 * Chassis_Status.V_A_Rpm[0] * Chassis_Status.V_A_Rpm[0]
//																		+ Power_Status.k2_t * Power_Status.A_Motor_Out * Power_Status.A_Motor_Out +Power_Status.Static_Current;

//		Power_Status.End_Power[1] = Power_Status.B_Motor_Out * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_B_Rpm[0]
//																		+ Power_Status.k1 * Chassis_Status.V_B_Rpm[0] * Chassis_Status.V_B_Rpm[0]
//																		+ Power_Status.k2_t * Power_Status.B_Motor_Out * Power_Status.B_Motor_Out +Power_Status.Static_Current;

//		Power_Status.End_Power[2] = Power_Status.C_Motor_Out * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_C_Rpm[0]
//																		+ Power_Status.k1 * Chassis_Status.V_C_Rpm[0] * Chassis_Status.V_C_Rpm[0]
//																		+ Power_Status.k2_t * Power_Status.C_Motor_Out * Power_Status.C_Motor_Out +Power_Status.Static_Current;

//		Power_Status.End_Power[3] = Power_Status.D_Motor_Out * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_D_Rpm[0]
//																		+ Power_Status.k1 * Chassis_Status.V_D_Rpm[0] * Chassis_Status.V_D_Rpm[0]
//																		+ Power_Status.k2_t * Power_Status.D_Motor_Out * Power_Status.D_Motor_Out +Power_Status.Static_Current;
//		Power_Status.End_Total_Power = Power_Status.End_Power[0] + Power_Status.End_Power[1] + Power_Status.End_Power[2] + Power_Status.End_Power[3];

//	}
//	
//}










#include "Power_Task.h"

power_status_t Power_Status;
Robot_Chassis_Type_t Robot_Chassis_Type;
PID_t Power_Buffer;

// 功率优先功率打表
static const float chassis_power_first_power[10] = {60.0f,
                                                    65.0f,
                                                    70.0f,
                                                    75.0f,
                                                    80.0f,
                                                    85.0f,
                                                    90.0f,
                                                    95.0f,
                                                    100.0f,
                                                    100.0f,};

// 血量优先功率打表
static const float chassis_hp_first_power[10] = {45.0f,
                                                 50.0f,
                                                 55.0f,
                                                 60.0f,
                                                 65.0f,
                                                 70.0f,
                                                 75.0f,
                                                 80.0f,
                                                 90.0f,
                                                 100.0f,};

void Power_Init(void)
{
	Power_Status.Torque_Current_Coefficient = TorqueCoefficient;
	Power_Status.k2_t = K2_T;
	Power_Status.k1 = K1;
	Power_Status.Static_Current = Constant;
	Robot_Chassis_Type = Robot_Chassis_Type_HP;
		
	PID_Init(&Power_Buffer,      50,    5,     0,    1.0,      0,  0,  0,0,0,0,5,ANGLE,NONE);

}

void Power_Task(void)
{
	
}

void Power_Control(void)
{
	
	Power_Status.Total_Power = 0; //这句话确保每次进入这个函数时，算出的功率一定是本次的，不会累加 
	
	Power_Status.Buffer_Energy = Power_Heat_Data.buffer_energy; //底盘缓冲能量
	PID_Calculate(&Power_Buffer,Power_Status.Buffer_Energy,60); //控制底盘缓冲能量在20J左右
	
	if (Robot_Chassis_Type == Robot_Chassis_Type_HP)
	{
		Power_Status.Max_Power = chassis_hp_first_power[Robot_Status.robot_level - 1];
	}
	
	else if (Robot_Chassis_Type == Robot_Chassis_Type_Power)
	{
		Power_Status.Max_Power = chassis_power_first_power[Robot_Status.robot_level - 1];
	}
	
	Power_Status.Input_Power = Power_Status.Max_Power - Power_Buffer.Output; //输入功率在最大功率下浮动

	if (pm01_od.v_out > 1080) //超电电压大于12V
	{
		if(Mouse_Flag.V == 0)
		{
			if(Mouse_Flag.Shift == 1)
			{
				Power_Status.Max_Power = Power_Status.Input_Power + 50; //略大于最大功率，避免电容器一直充满，提高能量利用率
			}
			else
			{
				Power_Status.Max_Power = Power_Status.Input_Power - 10; //略大于最大功率，避免电容器一直充满，提高能量利用率
			}
		}
		else
		{
			Power_Status.Max_Power = Power_Status.Input_Power + 180;
		}
	}
	else //超电电压小于12V，停止使用超电
	{
		Mouse_Flag.Fast = 0;
		Mouse_Flag.Cap_State=0;
		Power_Status.Max_Power = Power_Status.Input_Power;
	}

	
	Power_Status.Original_Power[0] = Motor_A_Pid.Output * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_A_Rpm[0]
																	+ Power_Status.k1 * Chassis_Status.V_A_Rpm[0] * Chassis_Status.V_A_Rpm[0]
																	+ Power_Status.k2_t * Motor_A_Pid.Output * Motor_A_Pid.Output +Power_Status.Static_Current;

	Power_Status.Original_Power[1] = Motor_B_Pid.Output * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_B_Rpm[0]
																	+ Power_Status.k1 * Chassis_Status.V_B_Rpm[0] * Chassis_Status.V_B_Rpm[0]
																	+ Power_Status.k2_t * Motor_B_Pid.Output * Motor_B_Pid.Output +Power_Status.Static_Current;

	Power_Status.Original_Power[2] = Motor_C_Pid.Output * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_C_Rpm[0]
																	+ Power_Status.k1 * Chassis_Status.V_C_Rpm[0] * Chassis_Status.V_C_Rpm[0]
																	+ Power_Status.k2_t * Motor_C_Pid.Output * Motor_C_Pid.Output +Power_Status.Static_Current;

	Power_Status.Original_Power[3] = Motor_D_Pid.Output * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_D_Rpm[0]
																	+ Power_Status.k1 * Chassis_Status.V_D_Rpm[0] * Chassis_Status.V_D_Rpm[0]
																	+ Power_Status.k2_t * Motor_D_Pid.Output * Motor_D_Pid.Output +Power_Status.Static_Current;
	
	for(uint8_t i=0;i<4;i++)
	{
		if(Power_Status.Original_Power[i] >= 0)
		{
			Power_Status.Total_Power += Power_Status.Original_Power[i];
		}
		else
		{
			Power_Status.Max_Power += -Power_Status.Original_Power[i];
		}
	}
		
	Power_Status.MotorOut[0] = Motor_A_Pid.Output;
	Power_Status.MotorOut[1] = Motor_B_Pid.Output;
	Power_Status.MotorOut[2] = Motor_C_Pid.Output;
	Power_Status.MotorOut[3] = Motor_D_Pid.Output;
	
	if(Power_Status.Total_Power > (Power_Status.Max_Power))
	{
		Power_Status.Scaling_Factor = (Power_Status.Max_Power) / Power_Status.Total_Power;
		for(uint8_t i=0;i<4;i++)
		{
			if(Power_Status.Original_Power[i] >= 0)
			{
				Power_Status.Scaled_Down_Power[i] = Power_Status.Original_Power[i] * Power_Status.Scaling_Factor;
				Power_Status.QF_A = Power_Status.k2_t;
				Power_Status.QF_B[i] = Power_Status.Torque_Current_Coefficient * M3508[i].speed_rpm;
				Power_Status.QF_C[i] = Power_Status.k1 * M3508[i].speed_rpm * M3508[i].speed_rpm + Power_Status.Static_Current - Power_Status.Scaled_Down_Power[i];
				Power_Status.Quadratic_Formula[i] = Power_Status.QF_B[i] * Power_Status.QF_B[i] - 4 * Power_Status.QF_A * Power_Status.QF_C[i];

				if(Power_Status.Quadratic_Formula[i] < 0)
				{
					continue;
				}
				Power_Status.x1[i] = (-Power_Status.QF_B[i] + sqrtf(Power_Status.Quadratic_Formula[i])) / (2 * Power_Status.QF_A);
				Power_Status.x2[i] = (-Power_Status.QF_B[i] - sqrtf(Power_Status.Quadratic_Formula[i])) / (2 * Power_Status.QF_A);

				Power_Status.MotorOut[i] = (Power_Status.MotorOut[i]>=0) ? Power_Status.x1[i]:Power_Status.x2[i];
			}
		}
		Power_Status.A_Motor_Out = Power_Status.MotorOut[0];
		Power_Status.B_Motor_Out = Power_Status.MotorOut[1];
		Power_Status.C_Motor_Out = Power_Status.MotorOut[2];
		Power_Status.D_Motor_Out = Power_Status.MotorOut[3];
	}
	else
	{
		Power_Status.A_Motor_Out = Motor_A_Pid.Output;
		Power_Status.B_Motor_Out = Motor_B_Pid.Output;
		Power_Status.C_Motor_Out = Motor_C_Pid.Output;
		Power_Status.D_Motor_Out = Motor_D_Pid.Output;
	}
	
/*******************************************************************************************************
读取功率控制后的功率值
********************************************************************************************************/	
		Power_Status.End_Power[0] = Power_Status.A_Motor_Out * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_A_Rpm[0]
																		+ Power_Status.k1 * Chassis_Status.V_A_Rpm[0] * Chassis_Status.V_A_Rpm[0]
																		+ Power_Status.k2_t * Power_Status.A_Motor_Out * Power_Status.A_Motor_Out +Power_Status.Static_Current;

		Power_Status.End_Power[1] = Power_Status.B_Motor_Out * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_B_Rpm[0]
																		+ Power_Status.k1 * Chassis_Status.V_B_Rpm[0] * Chassis_Status.V_B_Rpm[0]
																		+ Power_Status.k2_t * Power_Status.B_Motor_Out * Power_Status.B_Motor_Out +Power_Status.Static_Current;

		Power_Status.End_Power[2] = Power_Status.C_Motor_Out * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_C_Rpm[0]
																		+ Power_Status.k1 * Chassis_Status.V_C_Rpm[0] * Chassis_Status.V_C_Rpm[0]
																		+ Power_Status.k2_t * Power_Status.C_Motor_Out * Power_Status.C_Motor_Out +Power_Status.Static_Current;

		Power_Status.End_Power[3] = Power_Status.D_Motor_Out * Power_Status.Torque_Current_Coefficient * Chassis_Status.V_D_Rpm[0]
																		+ Power_Status.k1 * Chassis_Status.V_D_Rpm[0] * Chassis_Status.V_D_Rpm[0]
																		+ Power_Status.k2_t * Power_Status.D_Motor_Out * Power_Status.D_Motor_Out +Power_Status.Static_Current;
		Power_Status.End_Total_Power = Power_Status.End_Power[0] + Power_Status.End_Power[1] + Power_Status.End_Power[2] + Power_Status.End_Power[3];


	
}


////Motor_A_Pid.Output;
////Motor_B_Pid.Output;
////Motor_C_Pid.Output;
////Motor_D_Pid.Output;


