/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Motor.h
  * @brief          : The header file of Motor.h 
  * @author         : GrassFan Wang
  * @date           : 2025/01/2
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */


/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DEVICE_MOTOR_H
#define DEVICE_MOTOR_H


/* Includes ------------------------------------------------------------------*/
#include "config.h"
#include "stm32h723xx.h"
#include "bsp_can.h"
#include "watchdog.h"
#include "fdcan.h"
#include "RMLibHead.h"
#include "arm_math.h"

#define RM3508_LIMIT 16000  //!<@brief RM3508的输出限幅
#define GM6020_LIMIT 29000  //!<@brief GM6020的输出限幅
#define RM3510_LIMIT 32767  //!<@brief RM3510的输出限幅
#define GM3510_LIMIT 29000  //!<@brief GM3510的输出限幅
#define M2006_LIMIT  10000  //!<@brief M2006 的输出限幅
/**
 * @brief typedef structure that contains the information for the motor FDCAN transmit and recieved .
 */
typedef struct
{
  FDCAN_HandleTypeDef   *hcan;
  uint32_t TxIdentifier;   /*!< Specifies FDCAN transmit identifier */
  uint32_t RxIdentifier;   /*!< Specifies FDCAN recieved identifier */
}Motor_CANFrameInfo_typedef;

typedef enum
{
    MOTOR_STOP = 0,
    MOTOR_ENALBED = 1,
	MOTOR_CLOSE = 2,
} Motor_Working_Type_e;

/* 电机正反转标志 */
typedef enum
{
    MOTOR_NORMAL = 0,
    MOTOR_REVERSE = 1
} Motor_Reverse_Flag_e;

/* 反馈量正反标志 */
typedef enum
{
    FEEDBACK_NORMAL = 0,
    FEEDBACK_REVERSE = 1
} Feedback_Reverse_Flag_e;

typedef enum
{
    MOTOR_FEED = 0,
    OTHER_FEED,
} Feedback_Source_e;

typedef enum
{ 
    PID_MODEL = 0, 
    MRAC_MODEL, 
    ADRC_MODEL, 
    SMC_MODEL
} controller_type_e;

typedef enum
{
    NONE_LOOP = 0,     // 单环
	CURRENT_LOOP = 1,  // 电流环
    SPEED_LOOP = 2,    // 速度环
    ANGLE_LOOP = 3,    // 位置环
}Closeloop_Type_e;

typedef enum
{
    NONE_FEEDFORWARD= 0x00,       // 不使能前馈
    SPEED_FEEDFORWARD = 0x01,    // 速度环前馈
    ANGLE_FEEDFORWARD = 0x10,      // 角度环前馈
} Feedfoward_Type_e;

#pragma pack(1)
/* 电机控制设置,包括闭环类型,反转标志和反馈来源 */
typedef struct {
    Motor_Reverse_Flag_e motor_reverse_flag;       // 电机是否反转
    Feedback_Reverse_Flag_e feedback_reverse_flag; // 反馈是否反向
    Feedback_Source_e angle_feedback_source;       // 角度反馈类型
	Feedback_Source_e speed_feedback_source;       // 速度反馈类型
	controller_type_e control_mode;                // 控制模式	
    Closeloop_Type_e close_loop_type;              // 使用闭环类型 默认位置环位最外环
	Feedfoward_Type_e feedfoward_type;             // 使用前馈类型
} Control_Setting_s;
#pragma pack()
#pragma pack(1)
typedef struct
{
   	Control_Setting_s motor_setting;        // 控制设置
	float output;
    float ref_speed;
    float ref_current;
    float ref_position;
    float fdb_current;
    float fdb_speed;
    float fdb_position;
	// 将会作为每个环的输入和输出顺次通过串级闭环
} Controller_s;
#pragma pack()

typedef float ( *ReachingLaw)(float data);

#pragma pack(1)

typedef struct Smc_config_t {
    float kp;                 // 常规滑动模糊面系数
  	float kd;  
	float kmax;               // 扰动增益系数
	ReachingLaw reaching_law; // 趋近
	float outputMax;          // 最大输出限幅
}Smc_config;

typedef struct Smc_t {
	Smc_config config;
	float error[2];
	float ref;
	float fdb;
	float output;
} Smc;
#pragma pack()

void SMC_Init(Smc* smc,Smc_config* config);
void SMC_Calc(Smc* smc, float ref, float fbd);
void SMC_SetConfig(Smc_config* config, float kp, float kd, float kmax, ReachingLaw reaching_law, float outputMax) ;

/**
 * @brief 寻找最短到达路径
 * @details
 *      <tr>输入期望值和电机机械角度，函数会将期望值处理成为机械角度为中心的值，并且是绝对的</p>
 *      其中Exp_是期望值的对称点
 *      归中方向示意图:
 *
 *          || <<<<< | >>>>>>>>>>>> | <<<<< ||
 *          0       Exp_           Exp     8191
 *          || >>>>> | <<<<<<<<<<<< | >>>>> ||
 *          0       Exp            Exp_    8191
 *
 *      使用方法：
 *          将返回值直接作为PID期望，实际值为电机编码值</tr>
 * @param[in] Mch 电机机械角度
 * @param[in] Exp 期望值
 * @return 映射过的期望值
 */
int16_t QuickCentering(int32_t Mch, uint16_t Exp);

/* 斜坡函数（float） */
float RAMP_float( float final, float now, float ramp );

float ReachingLaw_sqrt(float error);


#endif //DEVICE_MOTOR_H
