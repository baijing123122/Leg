#ifndef __WHEEL_KALMAN_H
#define __WHEEL_KALMAN_H

#include "kalman_filter.h"
#include "stdbool.h"


/* boolean type definitions */
#ifndef TRUE
#define TRUE 1 /**< boolean true  */
#endif

#ifndef FALSE
#define FALSE 0 /**< boolean fails */
#endif

typedef struct
{
	float actual_vel;      //车体实际速度
	float actual_acc;      //车体实际加速度
	float filter_vel;      //滤波后的速度
	float filter_acc;      //滤波后的加速度
	
	bool Change_QR_Flag;
	uint32_t dwt_v_kf;     //速度与加速度融合滤波的时间微分量
} 
Speed_Fusion_Parameter_t;

void V_Kf_Init(KalmanFilter_t *EstimateKF);
void adjustQR(KalmanFilter_t *EstimateKF,Speed_Fusion_Parameter_t *sp_fusion);
void V_Kf_Update(KalmanFilter_t *EstimateKF,Speed_Fusion_Parameter_t *sp_fusion,float dt);													 											 

//EXTERN部分
extern KalmanFilter_t V_kf;
extern Speed_Fusion_Parameter_t Speed_Fusion_Parameter;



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

