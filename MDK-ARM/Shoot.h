#ifndef __SHOOT_H
#define __SHOOT_H

#include "DJI_Motor.h"
//#include "pub_sub.h"
#include "robot_def.h"

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void Shoot_Init(void);

/**
 * @brief 云台任务
 * 
 */
void Shoot_Upeadt(void);


extern DJI_Motor_Instance *friction_r_front, *friction_l_front, *friction_u_front,*friction_r_behind, *friction_l_behind, *friction_u_behind,*Pluck;
#endif