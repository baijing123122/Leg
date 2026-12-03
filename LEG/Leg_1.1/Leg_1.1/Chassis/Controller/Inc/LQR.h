#ifndef __LQR_H
#define __LQR_H

#include "main.h"

#include "stdbool.h"
#include "Chassis_Task.h"

void LQR_Calc(bool l_mode,float s,float d_s,float phi,float d_phi,float theta_ll,float d_theta_ll,float theta_lr,float d_theta_lr,float theta_b,float d_theta_b,float *T_wl,float *T_wr,float *T_bl,float *T_br);

void Fitting_K_Calc(float L_l,float L_r);

#endif
