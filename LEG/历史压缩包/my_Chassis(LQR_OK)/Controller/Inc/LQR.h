#ifndef __LQR_H
#define __LQR_H

#include "main.h"

#include "Chassis_Task.h"
#include "Dji_Motor.h"


struct ChassisStatus;
struct VirtualLeg;

void Original_To_Real_K(float L_l,float L_r);

void LQR_Set_Target(float x, float v, float Yaw, float d_Yaw,float L_theta, float L_d_theta, float R_theta, float R_d_theta, float Pitch, float d_Pitch);
		
void LQR_Caluate(struct ChassisStatus *C_S, struct VirtualLeg *V_L, struct VirtualLeg *V_R);

extern float torque[4]; // Êä³öÁ¦¾Ø [×óÂÖ, ÓÒÂÖ]

extern float current[4];// ¿ØÖÆµçÁ÷ [×óÂÖ, ÓÒÂÖ]

extern float error[10];  // ×´Ì¬Îó²îÏòÁ¿

#endif
