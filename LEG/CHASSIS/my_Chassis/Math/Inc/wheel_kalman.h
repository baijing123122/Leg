#ifndef __WHEEL_KALMAN_H
#define __WHEEL_KALMAN_H

#include "kalman_filter.h"

/* boolean type definitions */
#ifndef TRUE
#define TRUE 1 /**< boolean true  */
#endif

#ifndef FALSE
#define FALSE 0 /**< boolean fails */
#endif




typedef struct
{
    uint8_t Initial_flag;

    float Q1; //位置估计过程噪声
    float Q2; //速度估计过程噪声
    float R1; //速度测量噪声

    float x;
    float x_v;

    uint32_t dt; // 姿态更新周期

    //卡方检验
    mat ChiSquare;
    float ChiSquare_Data[1];      // 卡方检验检测函数
    float ChiSquareTestThreshold; // 卡方检验阈值

} Wheel_Accel_Fusion_t; //轮式里程计与加速度计数据融合

extern Wheel_Accel_Fusion_t Wheel_Accel_Fusion;

void KF_Wheel_Accel_Init(float process_noise1, float process_noise2, float measure_noise);
void KF_Wheel_Accel_Update(float xv, float xa, float dt);


#endif // !_WHEEL_INS_H

/* 

 卡尔曼滤波使用流程

  1.选择状态量，观测量

  2.构建方程

  3.初始化参数（Q,R,x0,P）

	4.带入公式迭代

	5.调节超参数(Q，R)


F ： 状态转移矩阵，描述没有外界输入时，状态量（位置、速度）自己会怎么变化。
B ： 控制输入矩阵，把“控制量 u”（这里就是加速度计读到的加速度）转换成对状态的影响。
H ： 告诉你传感器读到的数据对应状态的哪几个分量。(测量值（轮速） = 0×位置 + 1×速度 → 只测速度，不测位置。)
Q ： 过程噪声协方差矩阵
R ： 测量噪声协方差矩阵
P ： 估计误差协方差矩阵
K ： 卡尔曼增益



*/

