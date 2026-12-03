#ifndef __LQR_H
#define __LQR_H

#include "main.h"


#include "Chassis_Task.h"

#define DEG_TO_RAD 0.01745329252f

void LQR_Init(void);

void LQR_SetPoint(float x, float v, float theta, float omega);

extern float current_x;
extern float current_v;
extern float current_theta;
extern float current_omega;

extern float current[2];// ¿ØÖÆµçÁ÷ [×óÂÖ, ÓÒÂÖ]

extern float error[4];  // ×´Ì¬Îó²îÏòÁ¿

#endif
