#ifndef _DJI_MOTOR_H
#define _DJI_MOTOR_H

#include "Motor.h"
#include "robot_def.h"

#define DJI_MOTOR_CNT 12     /* 使能大疆电机总数 */ 

/* 滤波系数设置为1的时候即关闭滤波 */  
// TODO 给不同的电机设置不同的低通滤波器惯性系数而不是统一使用宏
#define SPEED_SMOOTH_COEF 0.90f      // 最好大于0.85
#define CURRENT_SMOOTH_COEF 0.95f     // 必须大于0.9
#define ECD_ANGLE_COEF_DJI 0.0439453125f // (360/8192),将编码器值转化为角度制

#define RAD_2_DEGREE 57.2957795f    // 180/pi
#define DEGREE_2_RAD 0.01745329252f // pi/180

#define RPM_2_ANGLE_PER_SEC 6.0f       // ×360°/60sec
#define RPM_2_RAD_PER_SEC 0.104719755f // ×2pi/60sec


typedef enum{
    DJI_GM6020,
    DJI_M3508,
    DJI_M2006,
    DJI_MOTOR_TYPE_NUM,
}DJI_Motor_Type_e;


/**
 * @brief typedef structure that contains the data for the Motor Device.
 */
typedef struct 
{
  bool Initlized;   /*!< init flag */
  int16_t  Current;   /*!< Motor electric current */
  int16_t  Velocity;    /*!< Motor rotate velocity (RPM)*/
  int16_t  round;              //!<@brief 圈数
  int16_t  MchanicalAngle;   /*!< Motor encoder angle */
  int16_t  Last_MchanicalAngle;   /*!< previous Motor encoder angle */
  int32_t  Continuous_Mechanical_angle;
  float    Angle;   /*!< Motor angle in degree */
  float    Angle_DEG;
  float SpeedFilter;        //!<@brief 转速 /rpm
  float CurrentFilter;      //!<@brief 转矩电流
  uint8_t  Temperature;   /*!< Motor Temperature */
  uint16_t MotorCenter;
}DJI_Motor_Data_Typedef;
/**
 * @brief typedef structure that contains the information for the Damiao Motor Device.
 */
typedef struct
{
	DJI_Motor_Type_e Type;   /*!< Type of Motor */
    Motor_CANFrameInfo_typedef FDCANFrame;    /*!< information for the CAN Transfer */
    WatchDog_Init_config DJIMotor_Dog_Init;
}DJI_Motor_Info_Typedef;

typedef struct
{	
    Motor_CANFrameInfo_typedef FDCANFrame;    /*!< information for the CAN Transfer */
	DJI_Motor_Data_Typedef Data;	/*!< information for the Motor Device */
	Controller_s motor_controller;
	WatchDog_TypeDef* watchdog;
	DJI_Motor_Type_e Type;
	Motor_Working_Type_e stop_flag;

}DJI_Motor_Instance;

extern DJI_Motor_Instance* DJI_Motor_Init(DJI_Motor_Info_Typedef* _config);
extern void DJI_Motor_Info_Update(uint32_t *Identifier, uint8_t *Rx_Buf,DJI_Motor_Instance *DJI_Motor);
extern void DJIMotorEnable(DJI_Motor_Instance *motor);
extern void DJIMotorClose(DJI_Motor_Instance *motor );
extern void DJI_Motor_CAN_TxMessage(DJI_Motor_Instance *DJI_Motor,int16_t *txbuffer);

#endif