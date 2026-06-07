#ifndef __GIMBAL_H
#define __GIMBAL_H

#include "robot_def.h"
#include "DJI_Motor.h"
#include "DM_Motor.h"
/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void Gimbal_Init(void)
;

/**
 * @brief 云台任务
 * 
 */
void Gimbal_Task(void);

extern DJI_Motor_Instance *Gimbal_Small_Motor,*Glass_Motor;
extern DM_Motor_Instance *Yaw_Motor,*Pitch_Motor;
#endif
