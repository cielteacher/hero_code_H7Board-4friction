#ifndef _DM_MOTOR_H
#define _DM_MOTOR_H

#include "Motor.h"
#include "robot_def.h"

#define DMMOTOR_SPEED_SMOOTH_COEF 0.85f      // 最好大于0.85
#define DMMOTOR_CURRENT_SMOOTH_COEF 0.9f     // 必须大于0.9
#define ECD_ANGLE_COEF_DM 0.0439453125f      // (360/8192),将编码器值转化为角度制

/* 电机最大值 */
#define DM_MOTOR_CNT 4
typedef enum
{
	DM_4310,
	DM_8009,
	DM_3507,
	
}DM_Motor_Type_e;
/**
 * @brief  typedef enum that control mode the type of DM_Motor.
 */
typedef enum
{
    MIT,
	POSITION_VELOCITY,
	VELOCITY,
	Mode_1_4,
}DM_Motor_Control_Mode_Type_e;

/**
 * @brief  typedef enum that CMD of DM_Motor .
 */
typedef enum{
  Motor_Enable,
  Motor_Disable,
  Motor_Save_Zero_Position,
  DM_Motor_CMD_Type_Num,
}DM_Motor_CMD_Type_e;

/**
 * @brief typedef structure that contains the param range for the DM_Motor .
 */
typedef struct 
{
    float  P_MAX;
	float  V_MAX;
	float  T_MAX;
}DM_Motor_Param_Range_Typedef;

/**
 * @brief typedef structure that contains the data for the DJI Motor Device.
 */
typedef struct 
{
	
  bool Initlized;    /*!< init flag */
  uint8_t  State; 	 /*!< Motor Message */
  uint16_t  P_int;   /*!< Motor Positon  uint16 */
  uint16_t  V_int;   /*!< Motor Velocity uint16 */
  uint16_t  T_int;   /*!< Motor Torque   uint16 */
  float  Position;   /*!< Motor Positon  */
  float  Velocity;   /*!< Motor Velocity */
  float  Torque;     /*!< Motor Torque   */
  float  Temperature_MOS;   /*!< Motor Temperature_MOS   */
  float  Temperature_Rotor; /*!< Motor Temperature_Rotor */
  float  Angle;	
	
}DM_Motor_Data_Typedef;

typedef struct {
    uint16_t MechanicalAngle;   // 机械角度
    float Speed;               // 速率
    float TorqueCurrent; 	   // 力矩电流
    int16_t Mos_temperature;   // 线圈温度
	int16_t ERROR_Handle;      // 电机错误状态
	// 处理后数据
    uint16_t Last_MechanicalAngle; // 上次位置
	float SpeedFilter;         // 滤波后转速 /rpm
    float CurrentFilter;       // 滤波后转矩电流
	int32_t  Continuous_Mechanical_angle;
    int16_t Angle;             // 连续化角度
    int16_t LastAngle;         // 上次连续化角度
    float Angle_DEG;           // 连续化角度制角度
    int16_t round;             // 圈数
	uint16_t MotorCenter;
} DM_Motor_Data_1_4_Typedef;

typedef struct{
  	DM_Motor_Data_Typedef        Normal_Data;
    DM_Motor_Data_1_4_Typedef    one_to_four_data;
}DM_Motor_Date;
/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{
    DM_Motor_Type_e                 type;
	DM_Motor_Control_Mode_Type_e	Control_Mode;
    Motor_CANFrameInfo_typedef      FDCANFrame;   
	DM_Motor_Param_Range_Typedef    Param_Range; 
    WatchDog_Init_config            DMMotor_Dog_Init;
}DM_Motor_Info_Typedef;

typedef struct
{
    DM_Motor_Type_e                 type;
	DM_Motor_Control_Mode_Type_e	Control_Mode;
    Motor_CANFrameInfo_typedef      FDCANFrame;   
	DM_Motor_Param_Range_Typedef    Param_Range; 
    DM_Motor_Date                   Data;
	Controller_s                    motor_controller;
	WatchDog_TypeDef               *watchdog;
	Motor_Working_Type_e           stop_flag;
}DM_Motor_Instance;

/**
 * @brief typedef structure that contains the control information for the DM Motor Device .
 */
typedef struct
{
    float Position;
	float Velocity;
	float KP;
	float KD;
	float Torque;
	float Angle;
}DM_Motor_Contorl_Info_Typedef;




extern void DM_Motor_Info_Update(uint32_t *Identifier,uint8_t *Rx_Buf,DM_Motor_Instance *DM_Motor);

extern DM_Motor_Instance* DM_Motor_Init(DM_Motor_Info_Typedef* _config);

//extern void DM_Motor_Command(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame,DM_Motor_Instance *DM_Motor,uint8_t CMD);
extern void DM_Motor_Command(DM_Motor_Instance *DM_Motor,uint8_t CMD);

extern void DM_Motor_CAN_TxMessage(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame,DM_Motor_Instance *DM_Motor,float Postion, float Velocity, float KP, float KD, float Torque);

extern void DM_Motor1_4_CAN_TxMessage(DM_Motor_Instance* DM_Motor,int16_t *txbuffer);

extern void DMMotorEnable(DM_Motor_Instance *motor);
	
extern void DMMotorDisable(DM_Motor_Instance *motor);
#endif
