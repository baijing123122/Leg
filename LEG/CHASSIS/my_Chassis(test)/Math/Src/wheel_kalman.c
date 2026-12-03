#include "wheel_kalman.h"

Wheel_Accel_Fusion_t Wheel_Accel_Fusion; 

KalmanFilter_t KF_Wheel_Accel;

//卡尔曼滤波要开始喽


//基本初始化
void KF_Wheel_Accel_Init(float process_noise1, float process_noise2, float measure_noise)
{
	 Wheel_Accel_Fusion.Initial_flag = 1;
	
	 Wheel_Accel_Fusion.Q1 = process_noise1;
   Wheel_Accel_Fusion.Q2 = process_noise2;
   Wheel_Accel_Fusion.R1 = measure_noise;
	
	//状态变量维度 2 位置和速度
	//控制变量维度 1 加速度计输入（C板硬件）
	//观测量维度   1 通过3508的编码器算出的车体速度
	Kalman_Filter_Init(&KF_Wheel_Accel, 2, 1, 1);
	
  // 姿态初始化 
	// 储存状态估计值（滤波器结果）
  KF_Wheel_Accel.xhat_data[0] = 0;
  KF_Wheel_Accel.xhat_data[1] = 0;
	
	//观测矩阵	传感器测量的是状态的哪个分量
	//(测量值（轮速） = 0×位置 + 1×速度 -> 只测速度，不测位置。)
	KF_Wheel_Accel.H_data[0] = 0;
	KF_Wheel_Accel.H_data[1] = 1;
	
	
	//状态转移矩阵初始化
	//用来算出估计值
  KF_Wheel_Accel.F_data[0] = 1;
  KF_Wheel_Accel.F_data[3] = 1; //
	/*
	
	这里之所以是3，是因为这个F矩阵本来应该是二维的，
	但矩阵在内存中是按行主序（row-major） 存储的，
	即一行一行地放入一维数组的
		F矩阵 [1,dt;
					 0,1]
	*/
	
	//状态估计协方差初始化
	//就是用来存储“当前估计有多准”的矩阵，初值 1 表示初始时不太确定（方差为1），
	//随着滤波进行会被自动更新
  KF_Wheel_Accel.P_data[0] = 1;
  KF_Wheel_Accel.P_data[3] = 1;

	//先不写卡方检验
//	  //卡方检验
//    Matrix_Init(&Wheel_Accel_Fusion.ChiSquare, 1, 1, (float *)Wheel_Accel_Fusion.ChiSquare_Data);

//    // Wheel_Accel_Fusion.KF_Wheel_Accel.User_Func2_f = KF_Wheel_Accel_Test;
//    Wheel_Accel_Fusion.ChiSquareTestThreshold = 1e-3;
}

void KF_Wheel_Accel_Update(float xv, float xa, float dt)
{
		//确保一定完成初始化
    if (!Wheel_Accel_Fusion.Initial_flag)
    {
        KF_Wheel_Accel_Init(10, 10,1300);
    }
		
//    Wheel_Accel_Fusion.dt = dt;
		
		 // 填充状态转移矩阵
    KF_Wheel_Accel.F_data[1] = dt;

		// 修改B矩阵（控制矩阵）
    KF_Wheel_Accel.B_data[0] = 0.5f * dt * dt;
    KF_Wheel_Accel.B_data[1] = dt;
		/*	
		B矩阵 [0.5f * dt * dt;
					 dt]
		*/
		
		 // 修改输入u(控制输入)（轮速）
    KF_Wheel_Accel.ControlVector[0] = xa;

		// 修改测量向量（陀螺仪的值）
    KF_Wheel_Accel.MeasuredVector[0] = xv;

		 // 修改过程噪声矩阵（代表此时预测值的可信度）
    KF_Wheel_Accel.Q_data[0] = Wheel_Accel_Fusion.Q1 * dt;
    KF_Wheel_Accel.Q_data[3] = Wheel_Accel_Fusion.Q2 * dt;
/*
	Q = [ Q1*dt  ，   0   ; 
			    0    ， Q2*dt ]
*/	
	   // 修改测量噪声矩阵(代表此时测量值的可信度)
    KF_Wheel_Accel.R_data[0] = Wheel_Accel_Fusion.R1;

		//卡尔曼的运算核心，但都已被封装好
    Kalman_Filter_Update(&KF_Wheel_Accel);

		//储存算好的值
    Wheel_Accel_Fusion.x   = KF_Wheel_Accel.FilteredValue[0];
    Wheel_Accel_Fusion.x_v = KF_Wheel_Accel.FilteredValue[1];

}	

