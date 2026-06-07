#include "Gimbal.h"
#include "motor.h"
#include "user_lib.h"
#include "bsp_dwt.h"
#include "pub_sub.h"
#include "Remote_Control.h"
#include "Task_INS.h"
#include "PID.h"
#include "tim.h"
#include "usb_task.h"
#include "user_lib.h"
#define DR16_Rocker_Pitch_Resolution (0.0006f * PI)
#define DR16_Rocker_Yaw_Resolution ( 0.002f * PI)
extern float Mouse_Sensitivity;
extern Gimbal_ctrl_cmd_t gimbal_control; 
extern ReceiveVisionData_t ReceiveVisionData;
float ABS(float x);
//#define YAW 0
//#define PITCH 1
//#define MIDDLE 0
//#define GYRO 1
//#define MECH 2
// yaw 9.7 0.3 -37   80 0.5 0
float servo_angle=0.0;
// pitch -120 0 5 8 0.5 0   -360 0 9.8
static void Gimbal_Stop();
static void Gimbal_GYRO_Calc();
static void Gimbal_AIM_Calc();
static void Gimbal_MIDDLE_Calc();
static float auto_rotate_param(void);

static int16_t can2_send[4];
DJI_Motor_Instance *Gimbal_Small_Motor;  
DM_Motor_Instance  *Yaw_Motor, *Pitch_Motor;

/* 位置环PID为底盘跟随解算旋转速度 */
static PID_Smis Chassis_Rotate_PIDS = {.Kp = 1.0f, .Ki = 0, .Kd = -8.0f, .interlimit = 1500, .outlimit = 2000*PI, .DeadBand = 0, .inter_threLow = 500, .inter_threUp = 2000};     // 底盘跟随   位置环
static PID Chassis_Rotate_PID = {.Kp = 1.0f, .Ki = 0.0f, .Kd = 0, .interlimit = 4500 * PI, .outlimit =  4000*PI, .DeadBand = 0, .inter_threLow = 10*PI, .inter_threUp = 4000*PI};     // 速度环
// 前反馈
static FeedForward_Typedef FF_Mose_rotete = { .K1 = 30.0f, .K2 = 0.0f, .K3 = 0.0f, .OutMax = 3000 * PI, .DWT_CNT = 0};
static FeedForward_Typedef FF_Remote_rotete = { .K1 = 15.0f, .K2 = 0.0f, .K3 = 0.0f, .OutMax = 8000 * PI, .DWT_CNT = 0};
static FeedForward_Typedef GimbalYaw_FF = { .K1 = 0.0f, .K2 = 20.0f, .K3 = 0.0f , .OutMax = 3000, .DWT_CNT = 0};

static PID_Smis Gimbal_Pos_PID[2][4] ={{{.Kp = 12.0f, .Ki = 0, .Kd = -45.0f, .interlimit = 3000, .outlimit = 20000, .DeadBand = 0.1f, .inter_threLow = 50, .inter_threUp = 500 },    //yaw 陀螺仪
	                                    {.Kp = 22.0f, .Ki = 0, .Kd = -20.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 50, .inter_threUp = 500 },   //yaw 机械
										{.Kp = 10.0f, .Ki = 0, .Kd = -20.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 50, .inter_threUp = 500 },   //yaw 归中
										{.Kp = 15.0f, .Ki = 0.1f, .Kd = -42.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 50, .inter_threUp = 500 }},	//yaw 自瞄
									   {{.Kp = -15.0f, .Ki = 0, .Kd = 10.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 50, .inter_threUp = 500 },   //pitch 陀螺仪
										{.Kp = 28.0f, .Ki = 0, .Kd = -22.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 50, .inter_threUp = 500},   //pitch 机械
                                        {.Kp = 30.0f, .Ki = 0, .Kd = -25.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 50, .inter_threUp = 500},   //pitch 归中
										{.Kp = -240.0f, .Ki = 0, .Kd = 7.0f, .interlimit = 3000, .outlimit = 25000, .DeadBand = 0.1f, .inter_threLow = 50, .inter_threUp = 500}}};	//pitch 自瞄
static PID Gimbal_Speed_PID[2][4] = {{{.Kp = 80.0f, .Ki = 0.5f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 24000, .DeadBand = 2, .inter_threLow = 500, .inter_threUp = 1000},
	                                  {.Kp = 2.0f, .Ki = 0.5f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 24000, .DeadBand = 2, .inter_threLow = 500, .inter_threUp = 1000},
	                                  {.Kp = 2.0f, .Ki = 0.5f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 24000, .DeadBand = 2, .inter_threLow = 500, .inter_threUp = 1000},
									  {.Kp = 110.0f, .Ki = 0.5f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 24000, .DeadBand = 2, .inter_threLow = 500, .inter_threUp = 1000}},
		                             {{.Kp = 80.0f, .Ki = 0.0f, .Kd = 10.0f, .interlimit = 3000, .outlimit = 24000, .DeadBand = 2, .inter_threLow = 500, .inter_threUp = 1000},
									  {.Kp = 80.0f, .Ki = 0.5f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 24000, .DeadBand = 1, .inter_threLow = 500, .inter_threUp = 1000},
                                      {.Kp = 2.5f, .Ki = 0.5f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 24000, .DeadBand = 2, .inter_threLow = 500, .inter_threUp = 1000},
									  {.Kp = 12.0f, .Ki = 0.5f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 24000, .DeadBand = 2, .inter_threLow = 500, .inter_threUp = 1000}}};
void Gimbal_Init()
{
	 DM_Motor_Info_Typedef DM_Yaw_Motor =
	{
		.type =DM_4310,
		.Control_Mode = Mode_1_4,
		.FDCANFrame ={
			 .hcan         = &hfdcan3,	
			 .TxIdentifier = 0x3fe,
			 .RxIdentifier = 0x302,
		},
		.DMMotor_Dog_Init ={
		.dog_name = "Yaw",
		}
	};
		DM_Motor_Info_Typedef DM_Pitch_Motor =
	{
		.type =DM_4310,
		.Control_Mode = Mode_1_4,
		.FDCANFrame ={
			 .hcan         = &hfdcan3,	
			 .TxIdentifier = 0x3fe,
			 .RxIdentifier = 0x301,
		},
		.DMMotor_Dog_Init ={
		.dog_name = "Pitch",
		}
	};

	Yaw_Motor          = DM_Motor_Init (&DM_Yaw_Motor);
	Pitch_Motor        = DM_Motor_Init (&DM_Pitch_Motor);	  
}

void Gimbal_Task()
{
   if(Yaw_Motor->watchdog->state == Dog_Online && Pitch_Motor->watchdog->state == Dog_Online){
     switch(gimbal_control.mode){
		 case GIMBAL_ZERO_FORCE :
			Gimbal_Stop();break;
		 case GIMBAL_GYRO_MODE :
			Gimbal_GYRO_Calc();auto_rotate_param();break;
		 case GIMBAL_MECH_MODE :break;
	     case GIMBAL_AIM_MODE:
			 Gimbal_AIM_Calc();break;
         case GIMBAL_MIDDLE:	
        	Gimbal_MIDDLE_Calc();break;	
         case GIMBAL_SYSTEM_MODE :
//            Gimbal_SystemCalc(0, 15000);	
         default :
            Gimbal_Stop();break;			 
	 }
   }
}

static void Gimbal_GYRO_Calc(){
    static int16_t can3_dm_send[4];
	static float deadline_pitch,deadline_yaw;
	
	deadline_yaw = INS_Info.Gyro[2];//yaw陀螺仪速度
	deadline_limit(deadline_yaw,0.005f);
	PID_Control_Smis(INS_Info.Yaw_TolAngle,gimbal_control.Gyro_Ref.Yaw,&Gimbal_Pos_PID[0][0],deadline_yaw);
    PID_Control(INS_Info.Gyro[2],Gimbal_Pos_PID[0][0].pid_out,&Gimbal_Speed_PID[0][0]);
//	if(sign(gimbal_control.rotate_feedforward) == sign(Gimbal_Pos_PID[0][0].pid_out))
//		PID_Control(INS_Info.Yaw_TolAngle,Gimbal_Pos_PID[0][0].pid_out + gimbal_control.Feedback_Speed.Yaw * 7.0f - gimbal_control.rotate_feedforward * 2.5f, &Gimbal_Speed_PID[0][0]);
//	else
//	    PID_Control(INS_Info.Yaw_TolAngle,Gimbal_Pos_PID[0][0].pid_out + gimbal_control.Feedback_Speed.Yaw * 7.0f - gimbal_control.rotate_feedforward * 2.5f, &Gimbal_Speed_PID[0][0]);
     	can3_dm_send[1] = (int16_t)Gimbal_Speed_PID[0][0].pid_out;
	    DM_Motor1_4_CAN_TxMessage(Yaw_Motor,can3_dm_send);
	
	if(gimbal_control.Pitch_mode == PITCH_GYRO){
	  deadline_pitch = INS_Info.Gyro[0];
	  deadline_limit(deadline_pitch,0.01f);
	  PID_Control_Smis(INS_Info.Pitch_Angle,gimbal_control.Gyro_Ref.Pitch,&Gimbal_Pos_PID[1][0],deadline_pitch);
	  PID_Control(deadline_pitch,Gimbal_Pos_PID[1][0].pid_out + gimbal_control.Feedback_Speed.Pitch * 0.8f,&Gimbal_Speed_PID[1][0]);
	  can3_dm_send[0] = Gimbal_Speed_PID[1][0].pid_out;
	}else{
	  deadline_pitch = Pitch_Motor->Data.one_to_four_data.SpeedFilter;
	  PID_Control_Smis(Pitch_Motor->Data.one_to_four_data.Angle_DEG,gimbal_control.Mech_Ref.Pitch,&Gimbal_Pos_PID[1][1],deadline_pitch*PI/30);
	  PID_Control(deadline_pitch*PI/30,Gimbal_Pos_PID[1][1].pid_out +gimbal_control.Feedback_Speed.Pitch * 0.0f,&Gimbal_Speed_PID[1][1]);
	  can3_dm_send[0] = Gimbal_Speed_PID[1][1].pid_out;
	}
	DM_Motor1_4_CAN_TxMessage(Pitch_Motor,can3_dm_send);
	
    PID_IoutReset(&Gimbal_Speed_PID[0][0]);
	PID_IoutReset(&Gimbal_Speed_PID[1][0]);
	PID_IoutReset(&Gimbal_Speed_PID[1][1]);
}

static void Gimbal_AIM_Calc()
{
    static int16_t can3_dm_send[4];
	static float deadline_pitch,deadline_yaw;
	
	deadline_yaw = INS_Info.Gyro[2];
	deadline_limit(deadline_yaw,0.005f);
	PID_Control_Smis(INS_Info.Yaw_TolAngle,gimbal_control.Gyro_Ref.Yaw,&Gimbal_Pos_PID[0][3],deadline_yaw);
    PID_Control(INS_Info.Gyro[2],Gimbal_Pos_PID[0][3].pid_out + ReceiveVisionData.data.Ref_Vyaw ,&Gimbal_Speed_PID[0][3]);
//	if(sign(gimbal_control.rotate_feedforward) == sign(Gimbal_Pos_PID[0][0].pid_out))
//		PID_Control(INS_Info.Yaw_TolAngle,Gimbal_Pos_PID[0][0].pid_out + gimbal_control.Feedback_Speed.Yaw * 7.0f - gimbal_control.rotate_feedforward * 2.5f, &Gimbal_Speed_PID[0][0]);
//	else
//	    PID_Control(INS_Info.Yaw_TolAngle,Gimbal_Pos_PID[0][0].pid_out + gimbal_control.Feedback_Speed.Yaw * 7.0f - gimbal_control.rotate_feedforward * 2.5f, &Gimbal_Speed_PID[0][0]);
        can3_dm_send[1] = (int16_t)(Gimbal_Speed_PID[0][3].pid_out + ReceiveVisionData.data.Ref_aYaw);
	    DM_Motor1_4_CAN_TxMessage(Yaw_Motor,can3_dm_send);
	
	if(gimbal_control.Pitch_mode == PITCH_GYRO){
	  deadline_pitch = INS_Info.Pitch_Gyro;
	  deadline_limit(deadline_pitch,0.01f);
	  PID_Control_Smis(INS_Info.Pitch_Angle,gimbal_control.Gyro_Ref.Pitch,&Gimbal_Pos_PID[1][3],deadline_pitch);
	  PID_Control(deadline_pitch,Gimbal_Pos_PID[1][3].pid_out + gimbal_control.Feedback_Speed.Pitch * 0.8f + ReceiveVisionData.data.Ref_Vpitch,&Gimbal_Speed_PID[1][3]);
	  can3_dm_send[0] = Gimbal_Speed_PID[1][3].pid_out + ReceiveVisionData.data.Ref_aPitch;
	}else{
	  deadline_pitch = Pitch_Motor->Data.one_to_four_data.SpeedFilter;
	  PID_Control_Smis(Pitch_Motor->Data.one_to_four_data.Angle_DEG,gimbal_control.Mech_Ref.Pitch,&Gimbal_Pos_PID[1][3],deadline_pitch*PI/30);
	  PID_Control(deadline_pitch*PI/30,Gimbal_Pos_PID[1][3].pid_out +gimbal_control.Feedback_Speed.Pitch * 0.6f,&Gimbal_Speed_PID[1][3]);
	  can3_dm_send[0] = Gimbal_Speed_PID[1][3].pid_out;
	}
	DM_Motor1_4_CAN_TxMessage(Pitch_Motor,can3_dm_send);
	
    PID_IoutReset(&Gimbal_Speed_PID[0][3]);
	PID_IoutReset(&Gimbal_Speed_PID[1][3]);
}
static void Gimbal_MIDDLE_Calc()
{
    static int16_t can3_dm_send[4];
	float deadline_pitch ;
	float ramp_yaw;
	if(gimbal_control.mode == GIMBAL_MIDDLE)
	{  
		auto_rotate_param();
//		ramp_yaw = RAMP_float(gimbal_control.Mid_Ref.Yaw,Yaw_Motor->Data.one_to_four_data.Continuous_Mechanical_angle,50.0f);
	    PID_Control_Smis(Yaw_Motor->Data.one_to_four_data.Continuous_Mechanical_angle,gimbal_control.Mid_Ref.Yaw,&Gimbal_Pos_PID[0][2],Yaw_Motor->Data.one_to_four_data.SpeedFilter);
		PID_Control(Yaw_Motor->Data.one_to_four_data.SpeedFilter,Gimbal_Pos_PID[0][2].pid_out,&Gimbal_Speed_PID[0][2]);
		can3_dm_send[1] = Gimbal_Speed_PID[0][2].pid_out;
		DM_Motor1_4_CAN_TxMessage(Yaw_Motor,can3_dm_send);
		
		deadline_pitch = Pitch_Motor->Data.one_to_four_data.SpeedFilter;
		deadline_limit(deadline_pitch,0.01f);
		PID_Control_Smis(Pitch_Motor->Data.one_to_four_data.Angle_DEG,gimbal_control.Mid_Ref.Pitch,&Gimbal_Pos_PID[1][2],deadline_pitch*PI/30);
	    PID_Control(deadline_pitch*PI/30,Gimbal_Pos_PID[1][2].pid_out,&Gimbal_Speed_PID[1][2]);
		can3_dm_send[0] = Gimbal_Speed_PID[1][2].pid_out;
		DM_Motor1_4_CAN_TxMessage(Pitch_Motor,can3_dm_send);
	}
}	
static void Gimbal_Stop()
{
    static int16_t can2_dm_send[4];
	
	can2_dm_send[0] = 0;
	can2_dm_send[1] = 0;
	can2_dm_send[2] = 0;
	can2_dm_send[3] = 0;
	DM_Motor1_4_CAN_TxMessage(Yaw_Motor,can2_dm_send);
	
	PID_IoutReset(&Gimbal_Speed_PID[0][0]);
	PID_IoutReset(&Gimbal_Speed_PID[0][1]);
	PID_IoutReset(&Gimbal_Speed_PID[0][2]);
	PID_IoutReset(&Gimbal_Speed_PID[1][0]);
	PID_IoutReset(&Gimbal_Speed_PID[1][1]);
	PID_IoutReset(&Gimbal_Speed_PID[1][2]);
}

/**
 * @brief 底盘不同模式旋转速度解算 
 *
**/
float ff_cahssis_follow = 0;
float rotate_ = 0.0f;

static float auto_rotate_param()
{
	uint16_t roate_speed_MAX = 6000;   // 设置最大旋转速度
	float angle, offset_angle;
	int16_t yaw_mid;
	offset_angle = Yaw_Motor->Data.one_to_four_data.MechanicalAngle;
    
	float gyro_deadband = INS_Info.Gyro[2];
	deadline_limit(gyro_deadband, 0.05f);
	
	 gimbal_control.Mid_mode == FRONT ? ( yaw_mid = QuickCentering(offset_angle ,Yaw_Mid_Front) ) : ( yaw_mid = QuickCentering(offset_angle ,Yaw_Mid_Back) );
    if(gimbal_control.chassis_mode == CHASSIS_FOLLOW || gimbal_control.chassis_mode == CHASSIS_RISE)
	{
		PID_Control_Smis(offset_angle, yaw_mid,&Chassis_Rotate_PIDS, gimbal_control.rotate_feedforward);
		PID_Control(Yaw_Motor->Data.one_to_four_data.SpeedFilter, Chassis_Rotate_PIDS.pid_out, &Chassis_Rotate_PID);
		// 计算旋转速度前馈
		ff_cahssis_follow = remote_ctrl.RemoteMode == REMOTE_INPUT ? FeedForward_Calc(&FF_Remote_rotete, gimbal_control.Feedback_Speed.Yaw * 30)
						: FeedForward_Calc(&FF_Mose_rotete, gyro_deadband * 20);
		rotate_ = Chassis_Rotate_PID.pid_out;
		limit(rotate_, +roate_speed_MAX, -roate_speed_MAX);		
	}
	else if (gimbal_control.chassis_mode == CHASSIS_SPIN)
	{
		//按角度变速（头为前方，装甲板向前转的快，对角转的慢）（angle为比例）
//		if (offset_angle <= 7880 && offset_angle >= 5830)
//			angle = ABS(6855.0f - offset_angle) / 2050.57f;
//		if (offset_angle <= 5830 && offset_angle >= 3780)
//			angle = ABS(4805.0f - offset_angle) / 2050.57f;
//		if (offset_angle <= 3780 && offset_angle >= 1730)
//			angle = ABS(2755.0f - offset_angle) / 2050.57f;
//		if (offset_angle <= 1730 && offset_angle > 0)
//			angle = ABS(865.0f - offset_angle) / 2050.57f;
//		if (offset_angle <= 8191 && offset_angle >= 7880)
//			angle = ABS(8036 - offset_angle) / 2050.57f;
		rotate_ = 3000.0f * PI;// + 1500.0f * PI * arm_cos_f32(angle*PI);
//		rotate_ = 700.0f * PI + 800.0f * PI * arm_cos_f32(angle*PI);
	}
	else if (gimbal_control.chassis_mode == CHASSIS_NORMAL) 
	{
		if(remote_ctrl.RemoteMode == REMOTE_INPUT)
			 rotate_  = (float )remote_ctrl.Key_CH[2] * 2000 * PI + FeedForward_Calc(&FF_Remote_rotete, remote_ctrl.Key_CH[2]*0.5f);  
		else if(remote_ctrl.RemoteMode == KEY_MOUSE_INPUT)
			 rotate_  = (float )remote_ctrl.Mouse_Ch[0] * 2000 * PI + FeedForward_Calc(&FF_Mose_rotete, remote_ctrl.Mouse_Ch[0]*0.1f);
	} 
	else 
		rotate_ = 0;
    
    limit(rotate_, +roate_speed_MAX, -roate_speed_MAX);
	gimbal_control.rotate_speed = rotate_;
	return rotate_;
}

float ABS(float x)
{
	return ((x>0) ? x : -x);
}