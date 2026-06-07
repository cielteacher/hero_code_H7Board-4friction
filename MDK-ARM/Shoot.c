#include "Shoot.h"
#include "motor.h"
#include "PID.h"
#include "user_lib.h"
#include "bsp_dwt.h"
#include "pub_sub.h"
#include  "Remote_Control.h"
#include "usb_task.h"
#include "Referee_System.h"
extern Shoot_ctrl_cmd_t  shoot_control;  
extern Gimbal_ctrl_cmd_t gimbal_control;
extern ReceiveVisionData_t ReceiveVisionData;
extern Referee_System_Info_TypeDef Referee_System_Info;
uint8_t Add_Angle_Flag = 0;    
DJI_Motor_Instance *friction_r_front, *friction_l_front,*friction_r_behind, *friction_l_behind,*Pluck;
static float Angle_Target = 0;
static float RAMP_Angle_Target = 0;           //!< @brief 拨弹盘期望斜坡角度
static const uint16_t Stuck_thre = 800;                   //!< @brief 卡弹阈值，卡弹超过此时间便认为卡弹    
static uint8_t return_position_flag = 0;
PID Shoot_Speed_PID[2][2] = {{{.Kp = 10, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 16000, .DeadBand = 0.50f, .inter_threLow = 500, .inter_threUp = 1000},             // 摩擦轮左
	                          {.Kp = 10, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 16000, .DeadBand = 0.50f, .inter_threLow = 500, .inter_threUp = 1000}},             //摩擦轮右
            
                             {{.Kp = 10, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 16000, .DeadBand = 0.50f, .inter_threLow = 500, .inter_threUp = 1000},             // 摩擦轮左
	                          {.Kp = 10, .Ki = 0.0f, .Kd = 0.0f, .interlimit = 3000, .outlimit = 16000, .DeadBand = 0.50f, .inter_threLow = 500, .inter_threUp = 1000}}};             //摩擦轮右

PID_Smis Pluck_Place_PID = {.Kp = 15.0f, .Ki = 0, .Kd = -2.0f, .interlimit = 3000, .outlimit = 16000, .DeadBand = 0.0f, .inter_threLow = 500, .inter_threUp = 1000};         //拨弹盘单发位置环
PID Pluck_Speed_PID = {.Kp = 7.0f, .Ki = 0.0f, .Kd = 50.0f, .interlimit = 5000, .outlimit = 15000, .DeadBand = 0.0f, .inter_threLow = 20, .inter_threUp = 5000};  //拨弹盘单发速度环
PID Pluck_speed = {.Kp = 20.0f, .Ki = 0.0f, .Kd = -5.0f, .interlimit = 5000, .outlimit = 15000, .DeadBand = 0.0f, .inter_threLow = 20, .inter_threUp = 5000};  //拨弹盘单发速度环
static int16_t can1_send[4],can2_send[4],can3_send[4];
void Shoot_Normal();
void Shoot_Stop();
void Pin_Start();
void Pin_Stop();
	
void Shoot_Init()
{
										 
	DJI_Motor_Info_Typedef Shoot_Motor[4] = {

		[0] = {	
			.Type = DJI_M3508,
				.FDCANFrame = {
					      .hcan         = &hfdcan1,
						  .TxIdentifier = 0x200,
						  .RxIdentifier = 0x201,
					},
				.DJIMotor_Dog_Init ={
				.dog_name="fire_l_front",
				},
		},
		[1] = {	
			.Type = DJI_M3508,
				.FDCANFrame = {
					      .hcan         = &hfdcan1,
						  .TxIdentifier = 0x200,
						  .RxIdentifier = 0x202,
					},
				.DJIMotor_Dog_Init ={
				.dog_name="fire_r_front",
				},
				
		},
		[2] = {	
			.Type = DJI_M3508,
				.FDCANFrame = {
					      .hcan         = &hfdcan1,
						  .TxIdentifier = 0x200,
						  .RxIdentifier = 0x203,
					},
				.DJIMotor_Dog_Init ={
				.dog_name="fire_l_behind",
				},
			},
		[3] = {	
			.Type = DJI_M3508,
				.FDCANFrame = {
					      .hcan         = &hfdcan1,
						  .TxIdentifier = 0x200,
						  .RxIdentifier = 0x204,
					},
				.DJIMotor_Dog_Init ={
				.dog_name="fire_r_behind",
				},
		},
	};
	    DJI_Motor_Info_Typedef DJI_Pluck_Motor ={
	         .Type  = DJI_M3508,
		     .FDCANFrame ={
			    .hcan = &hfdcan2,
				.TxIdentifier = 0x200,
				.RxIdentifier = 0x204,
			 },
			 .DJIMotor_Dog_Init ={
			   .dog_name = "Pluck",
			 }
	};
	friction_l_front  = DJI_Motor_Init(&Shoot_Motor[0]);
	friction_r_front  = DJI_Motor_Init(&Shoot_Motor[1]);
	friction_l_behind = DJI_Motor_Init(&Shoot_Motor[2]);
	friction_r_behind = DJI_Motor_Init(&Shoot_Motor[3]);
	Pluck             = DJI_Motor_Init(&DJI_Pluck_Motor);
}	
static void Shoot_load_Update()
{
	static int16_t load_delta_pos = -1152 , pluck_compensation = -537;
    static uint16_t  stuck_time = 0, continue_tims = 0, continue_flag = 0,position_time = 0,stuck_target_flag = 0; //!< @brief 检测卡弹的时间 连发计时
	static float abs_deltaSpeed;
	static float Target_Continue_Speed = -360.0f * REDUCTION_RATIO_WHEEL / SHOOT_NUM_PER_CIRCLE * 1.5f;
	static float last_time,shoot_time = 0,last_shoot_time=0,shoot_delaytime=0;
	if(return_position_flag == 1 && remote_ctrl.RemoteMode != STOP)
	{
	  shoot_control.mode = SHOOT_POSITION;
	  shoot_control.bullet_mode = BULLET_REVERSE;
	}
	if(shoot_control.mode == SHOOT_ZERO_FORCE)
	{
	   	stuck_time = 0;
		Angle_Target = Pluck->Data.Angle_DEG;
		RAMP_Angle_Target = Pluck->Data.Angle_DEG;
		shoot_control.bullet_mode = BULLET_HOLDON;
		return_position_flag = 1;
	}else if(shoot_control.mode == SHOOT_STOP)
	{
	  stuck_time = 0;
	  shoot_control.bullet_mode = BULLET_HOLDON;
	}else{
		   if(shoot_control.mode == SHOOT_READY)
			 shoot_control.bullet_mode = BULLET_HOLDON;
		   
	      if(shoot_control.mode == SHOOT_NORMAL)
			 shoot_control.bullet_mode = BULLET_SINGLE;
		  if(friction_l_front->Data.SpeedFilter <= 3000 && friction_r_front->Data.SpeedFilter <= 3000)
		  {
//		     if(DWT_GetTimeline_ms() - last_time >= 1)
//			 {
//		       last_time = DWT_GetTimeline_ms();
//			   Angle_Target = Pluck->Data.Angle_DEG;
//		       RAMP_Angle_Target = Pluck->Data.Angle_DEG;
//			 }		  
            shoot_delaytime	= DWT_GetTimeline_ms() - shoot_time;	  
		  }
		  if(stuck_time > Stuck_thre)
			 shoot_control.mode = SHOOT_STUCKING;
		  if(shoot_control.bullet_mode != BULLET_CONTINUE && shoot_control.mode != SHOOT_STUCKING)
		  {
			abs_deltaSpeed = fabs(Pluck->Data.SpeedFilter);
			if(fabs(Pluck->Data.CurrentFilter) >= 9500 && abs_deltaSpeed <= 50.0f)
			   stuck_time ++;
			if(abs_deltaSpeed >= 100)
				stuck_time = 0;
		  } else if(shoot_control.bullet_mode == BULLET_CONTINUE && shoot_control.mode == SHOOT_NORMAL)
		  {
			 if(abs_deltaSpeed <= 50.0f)
				stuck_time  ++;
			 else
				 stuck_time = 0;
		  }
		  
		  if(shoot_control.mode == SHOOT_STUCKING)
		  {
			 stuck_time ++;
			 shoot_control.bullet_mode = BULLET_REVERSE;

			 if(stuck_time >= Stuck_thre * 1.3f)
				stuck_time = 0;
		  }else{
//			  if(shoot_control.mode == SHOOT_READY)
//				Add_Angle_Flag = 1;
			  if(Referee_System_Info.robot_status.shooter_barrel_heat_limit - Referee_System_Info.power_heat_data.shooter_42mm_barrel_heat < 1.0 * SHOOT_UNIT_HEAT_42MM && Referee_System_Info.game_status.game_progress == 4)
				  Add_Angle_Flag = 0;
			  if(DWT_GetTimeline_ms() - shoot_time <= 1000)
				  Add_Angle_Flag = 0;
			 if(Add_Angle_Flag == 1 && shoot_control.mode == SHOOT_NORMAL && shoot_control.bullet_mode != BULLET_CONTINUE)
			 {
			   switch(shoot_control.bullet_mode)
			   {
				   case BULLET_HOLDON :
					   Angle_Target = Angle_Target;
					   break;
				   case BULLET_SINGLE :
					   Angle_Target = Angle_Target + load_delta_pos;
					   break;
				   default :
					   break;  				   
			   }
			    Add_Angle_Flag = 0;
			    shoot_time = DWT_GetTimeline_ms();
			  } 
		  }  
	}
		  if((shoot_control.mode == SHOOT_STOP||shoot_control.mode == SHOOT_READY) && shoot_control.bullet_mode == BULLET_HOLDON)
		  {
			   RAMP_Angle_Target = RAMP_float(Angle_Target, RAMP_Angle_Target, 15);
			   PID_Control_Smis(Pluck->Data.Angle_DEG,RAMP_Angle_Target,&Pluck_Place_PID,Pluck->Data.SpeedFilter);
			   PID_Control(Pluck->Data.SpeedFilter,Pluck_Place_PID.pid_out,&Pluck_Speed_PID);
			   can2_send[3] = Pluck_Speed_PID.pid_out;
			   limit(can2_send[3], RM3508_LIMIT, -RM3508_LIMIT);
		  }
	      if(shoot_control.mode == SHOOT_NORMAL && shoot_control.bullet_mode == BULLET_SINGLE)
		  {
			   RAMP_Angle_Target = RAMP_float(Angle_Target, RAMP_Angle_Target, 15);
			   PID_Control_Smis(Pluck->Data.Angle_DEG,RAMP_Angle_Target,&Pluck_Place_PID,Pluck->Data.SpeedFilter);
			   PID_Control(Pluck->Data.SpeedFilter,Pluck_Place_PID.pid_out,&Pluck_Speed_PID);
			   can2_send[3] = Pluck_Speed_PID.pid_out;
			   limit(can2_send[3], RM3508_LIMIT, -RM3508_LIMIT);
		  }
          if(shoot_control.mode == SHOOT_NORMAL && shoot_control.bullet_mode == BULLET_CONTINUE)
		 {
				Angle_Target      = Pluck->Data.Angle_DEG;
				RAMP_Angle_Target = Pluck->Data.Angle_DEG;
				PID_Control(Pluck->Data.SpeedFilter,-250.0f,&Pluck_speed);
				can2_send[3] = Pluck_speed.pid_out;
				limit(can2_send[3], RM3508_LIMIT, -RM3508_LIMIT);
		 }	
 		  if(shoot_control.mode == SHOOT_STUCKING && shoot_control.bullet_mode == BULLET_REVERSE)
		 {
			 stuck_target_flag ++;
			 if(stuck_target_flag == 1)
    		   Angle_Target = Angle_Target - load_delta_pos;
			 RAMP_Angle_Target = Pluck->Data.Angle_DEG;
			 PID_Control(Pluck->Data.SpeedFilter,300.0f,&Pluck_speed);
			 can2_send[3] = Pluck_speed.pid_out;
			 limit(can2_send[3], RM3508_LIMIT, -RM3508_LIMIT);
		 }else
		     stuck_target_flag = 0;
		  if(shoot_control.mode == SHOOT_POSITION && shoot_control.bullet_mode == BULLET_REVERSE && return_position_flag == 1)
		  {
			if(Pluck->Data.CurrentFilter >= 3500 && Pluck->Data.SpeedFilter <= 50.0f)
			{
			  position_time ++;
			  if(position_time >= 800){
				PID_Control(Pluck->Data.SpeedFilter,0.0f,&Pluck_speed);   
                return_position_flag = 0;
				Angle_Target =  Pluck->Data.Angle_DEG + pluck_compensation;
				RAMP_Angle_Target = Pluck->Data.Angle_DEG;
			 }
		    }
			else{
			      PID_Control(Pluck->Data.SpeedFilter,500.0f,&Pluck_speed);
				  position_time = 0;
			}				
			 can2_send[3] = Pluck_speed.pid_out;
			 limit(can2_send[3], RM3508_LIMIT, -RM3508_LIMIT);
		  }
		 if(shoot_control.mode == SHOOT_ZERO_FORCE && shoot_control.bullet_mode == BULLET_HOLDON)
			 			 can2_send[3] = 0;
			 
		 DJI_Motor_CAN_TxMessage(Pluck,can2_send);
}	
void Shoot_friction_Update()
{
   if(shoot_control.mode == SHOOT_ZERO_FORCE)
   {
        can1_send[0] = 0;
		can1_send[1] = 0;
		can1_send[2] = 0;
		can1_send[3] = 0;
   }
   if(shoot_control.mode == SHOOT_STOP)
   {
		PID_Control(friction_l_front->Data.SpeedFilter, 0,&Shoot_Speed_PID[0][0]);
		PID_Control(friction_r_front->Data.SpeedFilter, 0,&Shoot_Speed_PID[0][1]);
		PID_Control(friction_l_behind->Data.SpeedFilter,0,&Shoot_Speed_PID[1][0]);
		PID_Control(friction_r_behind->Data.SpeedFilter,0,&Shoot_Speed_PID[1][1]);
        can1_send[0] = (int16_t)Shoot_Speed_PID[0][0].pid_out;
	    can1_send[1] = (int16_t)Shoot_Speed_PID[0][1].pid_out;
	    can1_send[2] = (int16_t)Shoot_Speed_PID[1][0].pid_out;
	    can1_send[3] = (int16_t)Shoot_Speed_PID[1][1].pid_out;  
   }
   if(shoot_control.mode == SHOOT_READY || shoot_control.mode == SHOOT_NORMAL || shoot_control.mode == SHOOT_STUCKING)
   {	 
		PID_Control(friction_l_front->Data.SpeedFilter, SHOOT_SPEED_Front,&Shoot_Speed_PID[0][0]);
		PID_Control(friction_r_front->Data.SpeedFilter,-SHOOT_SPEED_Front,&Shoot_Speed_PID[0][1]);
		PID_Control(friction_l_behind->Data.SpeedFilter, SHOOT_SPEED_Behind,&Shoot_Speed_PID[1][0]);
		PID_Control(friction_r_behind->Data.SpeedFilter,-SHOOT_SPEED_Behind,&Shoot_Speed_PID[1][1]);
		can1_send[0] = (int16_t)Shoot_Speed_PID[0][0].pid_out;
		can1_send[1] = (int16_t)Shoot_Speed_PID[0][1].pid_out;
		can1_send[2] = (int16_t)Shoot_Speed_PID[1][0].pid_out;
		can1_send[3] = (int16_t)Shoot_Speed_PID[1][1].pid_out;
   }  
    DJI_Motor_CAN_TxMessage(friction_l_front,can1_send);
}

void Shoot_Upeadt() 
{
   if(Pluck->watchdog->state !=Dog_Online )
   {
     shoot_control.mode = SHOOT_ZERO_FORCE;
     can1_send[0] = 0;can1_send[1] = 0;can1_send[2] = 0;can1_send[3] = 0;
     DJI_Motor_CAN_TxMessage(friction_l_front, can1_send);  
	}else{
	   	Shoot_load_Update();
     	Shoot_friction_Update();
   }
}
