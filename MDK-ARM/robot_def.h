#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "stdint.h"
#include "stdlib.h"

#define GIMBAL_BOARD  // 云台板

#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据

#define CHASSIS_MOVE 1
#define GIMBAL_MOVE  1
#define SHOOT_MOVE   1
/* 陀螺仪选择 */
#define BMI088_INS

/*  拨弹盘角度控制速度控制选择  */
#define LOADER_SPEED 0

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define Yaw_Mid_Front   174       //!< @brief Yaw轴电机中值（机器人前方）
/* 根据机器人正前方Yaw轴机械角度算出机器人剩下三个方向Yaw轴机械角度 */
#if (Yaw_Mid_Front + 2048) > 8191 
#define Yaw_Mid_Left Yaw_Mid_Front - 6143
#else
#define Yaw_Mid_Left Yaw_Mid_Front + 2048
#endif

#if (Yaw_Mid_Left + 2048) > 8191
#define Yaw_Mid_Back Yaw_Mid_Left - 6143
#else
#define Yaw_Mid_Back Yaw_Mid_Left + 2048
#endif

#if (Yaw_Mid_Back + 2048) > 8191
#define Yaw_Mid_Right Yaw_Mid_Back - 6143
#else
#define Yaw_Mid_Right Yaw_Mid_Back + 2048
#endif

//!< @brief Pitch轴电机归中机械角度
#define Pitch_Mid        176
//!< @brief Pitch轴电机上限位与水平位差值
#define P_ADD_limit      0
//!< @brief Pitch轴电机下限位与水平位差值
#define P_LOSE_limit     0
//!< @brief IMU上限位（Pitch轴）
#define IMU_UP_limit     35.0f
//!< @brief IMU下限位（Pitch轴）
#define IMU_DOWN_limit   -10.0f
//!< @brief IMU上限位（Pitch轴）
#define MCH_UP_limit     191.0f
//!< @brief IMU下限位（Pitch轴）
#define MCH_DOWN_limit   137.0f

// 发射参数
//!< @brief 摩擦轮电机速度环PID的期望值  /5800 3508电机Speed_Max: 
//#define SHOOT_SPEED_Front            3700
//#define SHOOT_SPEED_Behind           4000
#define SHOOT_SPEED_Front            3750			//11.5 m/s->11.7
#define SHOOT_SPEED_Behind           2800
//#define SHOOT_SPEED_Front            5000			//15.2+-0.3
//#define SHOOT_SPEED_Behind           2800
//#define SHOOT_SPEED_Front            5500			//15.8   16.5
//#define SHOOT_SPEED_Behind           2800
//#define SHOOT_SPEED_Front            5500			//15.9   16.4
//#define SHOOT_SPEED_Behind           3000
//#define SHOOT_SPEED_Front            5200			//
//#define SHOOT_SPEED_Behind           3200
//!< @brief 拨盘一圈的装载量
#define SHOOT_NUM_PER_CIRCLE   5
//!< @brief 拨弹盘电机连发时速度环PID的期望值 /19.0 (RPM) SHOOT_LOADER_MOTOR_ONE * 弹频
//#define PLUCK_SPEED         1500 
//!< @brief  摩擦轮半径(mm)
//#define SHOOT_RADIUS         0.30f
//!< @brief 摩擦轮周长(mm)
// #define SHOOT_PERIMETER       SHOOT_RADIUS * 2 * PI
//!< @brief 一发弹丸拨弹盘电机转过的机械角度
#define SHOOT_LOADER_MOTOR_ONE 360.0 * SHOOT_MOTOR_DECELE_RATIO / SHOOT_NUM_PER_CIRCLE
//!< @brief 每发射一颗小弹增加的热量
#define SHOOT_UNIT_HEAT_17MM   5
//!< @brief 每发射一颗大弹丸增加的热量
#define SHOOT_UNIT_HEAT_42MM   100
//!< @brief 发射一发大弹丸摩擦轮电流超限时间(单位: ms)
#define SHOOT_UNIT_HEAT_TIME 250

/** @brief 机器人底盘修改的参数,单位位 m  **/
#define ANGLE2RADIAN (2.0f*PI/360.0f)
#define WHEEL_BASE  0.360           // 纵向轴距(前后方向)
#define TRACK_WIDTH 0.300           // 横向轮距(左右方向)
#define RADIUS_WHEEL 0.150          // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.20f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换 3508为19.2f

    // DR16摇杆对云台yaw灵敏度系数(0.002 * PI表示yaw速度最大时为1rpm)
#define DR16_Rocker_Yaw_Resolution ( 0.002f * PI)
    // DR16摇杆对云台pitch灵敏度系数(0.002 * PI表示pitch速度最大时为1rpm)
#define DR16_Rocker_Pitch_Resolution (0.0006f * PI)
    // DR16鼠标云台yaw灵敏度系数
#define DR16_Mouse_Yaw_Angle_Resolution 1.0f
    // DR16鼠标云台pitch灵敏度系数
#define DR16_Mouse_Pitch_Angle_Resolution 0.6f

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

/**@brief 去除遥控器摇杆死区 */
#define DEADLINE_LIMIT(value, dealine)                     \
	{                                                      \
		if ((value) <= (dealine) && (value) >= -(dealine)) \
			value = 0;                                     \
	}

/**
 * @brief 限幅宏函数 
 * @param IN 限幅变量
 * @param MAX 最大值
 * @param MIN 最小值
 */
#define limit(IN, MAX, MIN) \
    if (IN < MIN)           \
        IN = MIN;           \
    if (IN > MAX)           \
        IN = MAX
	
#pragma pack(1) // 压缩结构体,取消字节对齐
/* -------------- 基本控制模式和数据类型定义 -------------- */

// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
	Robot_RUNNING,
} Robot_Status_e;

// 对模块状态定义
typedef enum
{
	Device_Offline = 0,         //!< @brief 设备离线
	Device_Online  = 1,	        //!< @brief 设备在线
	Device_Error   = 2	        //!< @brief 设备错误        
} DeviceState_e;

// 底盘模式控制
typedef enum
{
    CHASSIS_ZERO_FORCE = 0, //!< @brief  电流零输入
    CHASSIS_FOLLOW,         //!< @brief  跟随模式，底盘叠加角度环控制
    CHASSIS_SPIN,           //!< @brief  小陀螺模式
	CHASSIS_RISE,
    CHASSIS_NORMAL,         //!< @brief  不跟随，允许全向平移
    CHASSIS_CHECK,     //!< @brief  导航模式
} Chassis_mode_e;


// 云台模式设置
typedef enum {
    GIMBAL_ZERO_FORCE = 0,  //!< @brief 电流零输入
	GIMBAL_MECH_MODE  = 1,       //!< @brief 机械,云台跟随底盘
	GIMBAL_GYRO_MODE  = 2,       //!< @brief 陀螺仪,底盘跟随云台
	GIMBAL_AIM_MODE   = 3,        //!< @brief 云台自瞄
	GIMBAL_MIDDLE     = 4,          //!< @brief 云台归中
	GIMBAL_SYSTEM_MODE= 5,     //!< @brief 云台系统辨识模式
} Gimbal_mode_e;

// 云台模式设置
typedef enum {
    PITCH_GYRO = 0,  //!< @brief PITCH陀螺仪模式
	PITCH_MECH,      //!< @brief PITCH机械模式
} Pitch_mode_e;

// 发射模式设置
typedef enum {
    SHOOT_ZERO_FORCE = 0,     //!< @brief  电流零输入
	SHOOT_AIM        = 1,     //!< @brief  自瞄控制发射
	SHOOT_STOP       = 2,     //!< @brief  停止发射（摩擦轮、拨弹盘停止）
	SHOOT_READY      = 3,     //!< @brief  准备发射（摩擦轮启动）
    SHOOT_STUCKING   = 4,     //!< @brief  卡弹退弹中
	SHOOT_NORMAL     = 5,     //!< @brief  进入发射模式
	SHOOT_POSITION   = 6,     
	SHOOT_CHEAKOUT   = 7,     //!< @brief  检录模式
} Shoot_mode_e;

/* 云台归中位置 */
typedef enum{
	FRONT = 0,       //!< @brief   前方
	BACK  = 1,       //!< @brief   后方
} eMidMode;


// 发射类型运行模式
typedef enum  {
    BULLET_HOLDON   = 0, //!< @brief 拨弹盘停止
    BULLET_REVERSE,    //!< @brief 反转，卡弹处理
    BULLET_SINGLE,     //!< @brief 单发
    BULLET_CONTINUE,   //!< @brief 连发
} Bullet_mode_e;

/**
 * @brief 云台角度结构体
 */
typedef struct {
    float Pitch;               //!< @brief Pitch轴角度
    float Yaw;                 //!< @brief Yaw轴角度
} PTZAngle_Ref_t;

typedef struct {
	float X;
	float Y;
	float Omega;
}Chassis_speed_s;

// 对发射机构的控制量
typedef struct  {
    Shoot_mode_e mode;
    Bullet_mode_e bullet_mode;    // 发射模式
    uint16_t bullet_speed;      // 弹速
    float fire_rate;            // 射频（发/秒）
    int16_t heat_limit_remain;  // 剩余热量，cooling_limit-cooling_heat
	uint16_t shoot_barrel_cooling;
    uint8_t game_progress;     // 比赛状态
} Shoot_ctrl_cmd_t;

// 对云台的控制量
typedef struct {
    Gimbal_mode_e mode;
    Gimbal_mode_e last_mode;
	Chassis_mode_e chassis_mode;
	Shoot_mode_e shoot_mode;
    PTZAngle_Ref_t Gyro_Ref;
    PTZAngle_Ref_t Mech_Ref;
	eMidMode       Mid_mode;     // 归中角度
	PTZAngle_Ref_t Mid_Ref;
	PTZAngle_Ref_t Feedback_Speed; // 云台前馈角速度
    float rotate_feedforward;  // 小陀螺前馈 云台跟随底盘用
	float rotate_speed;        // 底盘旋转速度 
	Pitch_mode_e Pitch_mode;
} Gimbal_ctrl_cmd_t;

// 上下板UI绘制通信
typedef enum {
	Gimbal_offline = 0,    
	Gimbal_online  = 1,     
}Gimbal_status_e;

typedef enum {
	shoot_offline = 0,     
	shoot_online  = 1,      
}shoot_status_e;

typedef enum {
	gimbal_front = 0,
    gimbal_back  = 1,	
}gimbal_direction_e;

typedef enum {
	vision_offline = 0,   
	vision_online  = 1,    
}vision_status_e;

typedef enum
{
    chassis_stop = 0, 
	chassis_normal = 1,      
	chassis_spin = 2,          
	chassis_rise_mid = 3,
	chassis_rise_high = 4,
    chassis_follow = 5,    
    chassis_check = 5,    
} move_status_e;

typedef struct  {
    Gimbal_status_e Pitch :1;
    Gimbal_status_e Yaw : 1;
} Gimbal_status_t;

typedef enum {
    gimbal_normal  = 0,	
    gimbal_aim  = 1,	
}gimbal_mode_e;

typedef enum {
	shoot_mode_stop = 0,   
	shoot_mode_ready  = 1,   
    shoot_mode_fire = 2,
	shoot_mode_strucking = 3,
}shoot_mode_e;

typedef struct{
    Gimbal_status_t Gimbal_status; 
    shoot_status_e Shoot_status : 1; 	
    uint16_t gimbal_offset;	  	
    move_status_e move_status : 3;     
    vision_status_e vision_status : 1;
    gimbal_mode_e	gimbal_mode :1;
    shoot_mode_e shoot_mode : 2;
    int8_t dis;	
	uint8_t Key;  
}Gimbal_action_t;
	

/***  板间通信定义  ***/
// 云台->底盘数据包
typedef struct  {
    int16_t vx;            // 单位 基准速度的倍率（基准速度由底盘模块根据功率自动计算）
    int16_t vy;            // 单位 基准速度的倍率
    int16_t rotate;        // 单位 旋转速度度每秒
	uint8_t Close_flag;	   //!< @brief 底盘关闭标志位
    uint8_t Shift_flag;	   //!< @brief 底盘突破功率限制加速
} Gimbal_board_send_t;

#pragma pack()


#endif

