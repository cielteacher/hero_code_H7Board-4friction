#include "Gimbal_board_cmd.h"
#include "Task_Init.h"
#include "tim.h"
#include "Gimbal.h"
#include "Shoot.h"
// module
#include "remote_control.h"
#include "pub_sub.h"
#include "Ramp.h"
 // bsp
#include "bsp_dwt.h"

#include "ins_task.h"
#include "usb_task.h"
int number=0;
extern WatchDog_TypeDef *UsbDog;
extern ReceiveVisionData_t ReceiveVisionData;
extern uint8_t Add_Angle_Flag; 
static	Robot_Status_e robot_state;                       // 机器人整体工作状态
Gimbal_ctrl_cmd_t gimbal_control;                // 传递给云台的控制信息
Shoot_ctrl_cmd_t  shoot_control;       // 传递给发射的控制信息
uint8_t can_send_com[8];
static int FireFlag,cnt_pitch;
int aim_open_flag;
CANCommInstance *can_cmd_comm;
static	Gimbal_board_send_t    send_data;
static  Gimbal_action_t        Communication_Action_Tx;
static int mch_up_limit,mch_down_limit;
static uint16_t cnt = 0;
static int mid_flag=0;
float slope_thete = 0.0;
static void Gimbal_Refreeget(CANInstance *instance);
float Mouse_Sensitivity = 0.25f;
int8_t soft_reset = 0;
static Slope_s slope_X ,slope_Y ,slope_Omega;
void remote_mode_update();
void mouse_key_mode_update();
void Mid_mode_update();

void mousekey_GimbalChassis_default();
void Gimbal_Cmd_Init()
{
  
	
    Slope_Init(&slope_X, 6.0f / 1000.0f, 80.0f / 1000.0f, SLOPE_FIRST_REAL);
	Slope_Init(&slope_Y, 6.0f / 1000.0f, 80.0f / 1000.0f, SLOPE_FIRST_REAL);
	Slope_Init(&slope_Omega, 3.0f * PI / 1000.0f, 30.0f * PI / 1000.0f, SLOPE_FIRST_REAL);
}

void Gimbal_board_CMD_Update()
{ 
  static uint16_t tim;
	
  if(remote_ctrl.remote_dog->state != Dog_Online || Yaw_Motor->watchdog->state != Dog_Online || Pitch_Motor->watchdog->state != Dog_Online)
	  robot_state = ROBOT_STOP;
  else if(remote_ctrl.remote_dog->state == Dog_Online && robot_state == ROBOT_STOP)
	  robot_state = ROBOT_READY;
  if(robot_state == ROBOT_STOP){
  	gimbal_control.mode = GIMBAL_ZERO_FORCE;
	shoot_control.mode  = SHOOT_ZERO_FORCE;
	send_data.vx = 0;
	send_data.vy = 0;
	send_data.rotate = 0;
	remote_ctrl.key_count[KEY_PRESS][Key_R] = 0;
	remote_ctrl.key_count[KEY_PRESS][Key_Q] = 0;
	cnt_pitch = 0;
	send_data.Close_flag = 1;
	mid_flag =0;
	tim =0;
  }
  else if(robot_state == ROBOT_READY)
  {
    tim++;
	if(tim <30)
	{
	  #if   Yaw_Mid_Right < Yaw_Mid_Left	
	    if((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))
	  #elif Yaw_Mid_Right > Yaw_Mid_Left
	    if((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) ||  (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right)) 
		#endif
		gimbal_control.Mid_mode = FRONT;
	  else
		gimbal_control.Mid_mode = BACK;
 	   gimbal_control.mode = GIMBAL_ZERO_FORCE;
	}else if(tim < 2000){
	   	gimbal_control.mode = GIMBAL_MIDDLE;  // 云台归中 归中时先使用机械模式  后续考虑使用陀螺仪
		Mid_mode_update();
	}else{
	  tim = 0;
	  robot_state = Robot_RUNNING;
	  gimbal_control.mode = GIMBAL_GYRO_MODE; 
	}
  }else if(robot_state == Robot_RUNNING){
    switch(remote_ctrl.RemoteMode){
		case REMOTE_INPUT:
			remote_mode_update();send_data.Close_flag = 0; send_data.Shift_flag = 0;break;
		case KEY_MOUSE_INPUT:
			mouse_key_mode_update();send_data.Close_flag = 0; send_data.Shift_flag = 0;break;
		case STOP:
			gimbal_control.mode  = GIMBAL_ZERO_FORCE;
			shoot_control.mode   = SHOOT_ZERO_FORCE;
		    gimbal_control.Gyro_Ref.Yaw   = INS_Info.Yaw_TolAngle;  /* 陀螺仪模式 */
			gimbal_control.Gyro_Ref.Pitch = INS_Info.Pitch_Angle;
		    gimbal_control.Mech_Ref.Yaw   = Yaw_Motor->Data.one_to_four_data.Angle_DEG;
			gimbal_control.Mech_Ref.Pitch = Pitch_Motor->Data.one_to_four_data.Angle_DEG;
		    gimbal_control.chassis_mode = CHASSIS_ZERO_FORCE;
			send_data.Close_flag = 1;
			send_data.Shift_flag = 0;
		    break;
	}
  }
    FDCAN2_TxFrame.hcan = &hfdcan2; FDCAN2_TxFrame.Header.Identifier = 0x110;
    HAL_FDCAN_AddMessageToTxFifoQ(FDCAN2_TxFrame.hcan,&FDCAN2_TxFrame.Header,(uint8_t*)&send_data);
  
  
    Communication_Action_Tx.Gimbal_status.Pitch = (uint8_t)Yaw_Motor->watchdog->state;	  
	Communication_Action_Tx.Gimbal_status.Yaw   = (uint8_t)Pitch_Motor->watchdog->state;
    
    if(Pluck->watchdog->state == Dog_Online && friction_l_front->watchdog->state == Dog_Online && friction_r_front->watchdog->state == Dog_Online && 
		friction_l_behind->watchdog->state == Dog_Online && friction_r_behind->watchdog->state == Dog_Online )
	 Communication_Action_Tx.Shoot_status = 1;
	else
	 Communication_Action_Tx.Shoot_status = 0;
	if(Yaw_Motor->Data.one_to_four_data.MechanicalAngle - Yaw_Mid_Front >= 0)
     Communication_Action_Tx.gimbal_offset = (Yaw_Motor->Data.one_to_four_data.MechanicalAngle - Yaw_Mid_Front) * 0.0439453125f;
	if(Yaw_Motor->Data.one_to_four_data.MechanicalAngle - Yaw_Mid_Front < 0)
	 Communication_Action_Tx.gimbal_offset = (Yaw_Motor->Data.one_to_four_data.MechanicalAngle - Yaw_Mid_Front) * 0.0439453125f + 360;     
   	switch(gimbal_control.chassis_mode) {
			case 0: Communication_Action_Tx.move_status = 0;break;
			case CHASSIS_NORMAL: Communication_Action_Tx.move_status = 1;break;
			case CHASSIS_SPIN: Communication_Action_Tx.move_status = 2;break;
			case CHASSIS_RISE:Communication_Action_Tx.move_status = 3;break;
			case CHASSIS_FOLLOW:Communication_Action_Tx.move_status = 4;break;
		    case CHASSIS_CHECK :Communication_Action_Tx.move_status = 4;break;		
	        default: Communication_Action_Tx.move_status = 0;break;
	}	

	if(INS_Info.ins_dog->state == Dog_Online && UsbDog->state == Dog_Online && ReceiveVisionData.data.dis >= 0.2)
	     Communication_Action_Tx.vision_status = 1;
    else
		 Communication_Action_Tx.vision_status = 0;
	
	if(aim_open_flag == 0)
		Communication_Action_Tx.gimbal_mode = 0;
	if(aim_open_flag == 1)
		Communication_Action_Tx.gimbal_mode = 1;
	
	if(shoot_control.mode == SHOOT_STOP)
		Communication_Action_Tx.shoot_mode = 0;
	else if(shoot_control.mode == SHOOT_READY)
		Communication_Action_Tx.shoot_mode = 1;
	else if(shoot_control.mode == SHOOT_NORMAL && Add_Angle_Flag == 0)
		Communication_Action_Tx.shoot_mode = 1;
	else if(shoot_control.mode == SHOOT_NORMAL && Add_Angle_Flag == 1)
		Communication_Action_Tx.shoot_mode = 2;
	else if(shoot_control.mode == SHOOT_STUCKING)
		Communication_Action_Tx.shoot_mode = 3;
	else 
		Communication_Action_Tx.shoot_mode = 0;
	
	Communication_Action_Tx.dis = ReceiveVisionData.data.dis;
//	memcpy(can_send_com,(uint8_t*)&Communication_Action_Tx,sizeof(Gimbal_action_t));
	switch(cnt++)
	{
		case 0:FDCAN2_TxFrame.hcan = &hfdcan2; FDCAN2_TxFrame.Header.Identifier = 0x120; HAL_FDCAN_AddMessageToTxFifoQ(FDCAN2_TxFrame.hcan,&FDCAN2_TxFrame.Header,(uint8_t*)&Communication_Action_Tx);break;
	    case 8:cnt = 0;break;
	}
}

// 机器人等级 用于适应不同功率
static  float Level_Gain, chassis_offset;

void remote_mode_update()
{
  static int tim;
	static int count;
  static Chassis_speed_s planningVelocity, slpoeningVelocity;
	if(remote_ctrl.rc.pause == 0 && remote_ctrl.rc.fn_2 == 0 && remote_ctrl.rc.fn_1 == 0)
	{
		if(INS_Info.ins_dog->state == Dog_Online){
		      gimbal_control.mode  = GIMBAL_GYRO_MODE;
			  gimbal_control.chassis_mode = CHASSIS_FOLLOW;
		} else {
		        gimbal_control.mode = GIMBAL_ZERO_FORCE;
			    gimbal_control.chassis_mode = 0;
		}
	}	
     else if(remote_ctrl.rc.pause == 0 && remote_ctrl.rc.fn_2 == 0)
	 {
	      if(INS_Info.ins_dog->state == Dog_Online){
		      gimbal_control.mode  = GIMBAL_GYRO_MODE;
			  gimbal_control.chassis_mode = CHASSIS_NORMAL;
		  }else {  
			  gimbal_control.mode = GIMBAL_ZERO_FORCE;
			  gimbal_control.chassis_mode = 0;
		  }
	 }else if(remote_ctrl.rc.pause == 0 && remote_ctrl.rc.fn_2 == 1)
	 {
		 if(INS_Info.ins_dog->state == Dog_Online)
		 {				
			if(UsbDog->state == Dog_Online && ReceiveVisionData.data.dis >=0.2)
		  		gimbal_control.mode = GIMBAL_AIM_MODE;
			else
				  gimbal_control.mode = GIMBAL_GYRO_MODE;  
			   gimbal_control.chassis_mode = CHASSIS_NORMAL;
		 }else{
		        gimbal_control.mode = GIMBAL_ZERO_FORCE;
			    gimbal_control.chassis_mode = 0;
		  }
	 }else if(remote_ctrl.rc.pause == 1)
	 {
		 if(INS_Info.ins_dog->state == Dog_Online){
		      gimbal_control.mode  = GIMBAL_GYRO_MODE;
			  gimbal_control.chassis_mode = CHASSIS_CHECK;
		 } else {
		      gimbal_control.mode = GIMBAL_ZERO_FORCE;
			  gimbal_control.chassis_mode = 0;
		 }
		 shoot_control.mode = SHOOT_STOP;
		 
	 }
	if(remote_ctrl.rc.trigger == 1 && remote_ctrl.rc.fn_1 == 1)
	{
		if(gimbal_control.mode == GIMBAL_AIM_MODE)
		{
			if(ReceiveVisionData.data.FireFlag ==0)
				 shoot_control.mode  = SHOOT_NORMAL;
			if(ReceiveVisionData.data.FireFlag ==1)
			{
				shoot_control.mode = SHOOT_NORMAL;	
	            tim++;
				if(tim>50)
				{Add_Angle_Flag = 1;tim =0;}
			}
	    }
	   if(gimbal_control.mode  == GIMBAL_GYRO_MODE)
		   shoot_control.mode  = SHOOT_NORMAL;
	}else if(remote_ctrl.rc.trigger == 0 && remote_ctrl.rc.fn_1 == 1)
    {
		   	shoot_control.mode  = SHOOT_READY;
			Add_Angle_Flag = 1;
	   
	}else 
		  shoot_control.mode  = SHOOT_STOP;
     if(gimbal_control.mode == GIMBAL_GYRO_MODE) {
//	   if(fabs(slope_thete) >= 5)
		   gimbal_control.Pitch_mode = PITCH_MECH;
//	   else 
//	       gimbal_control.Pitch_mode = PITCH_GYRO;
	   
	   if(gimbal_control.Pitch_mode == PITCH_GYRO){
	       gimbal_control.Gyro_Ref.Pitch += remote_ctrl.Key_CH[2] * DR16_Rocker_Pitch_Resolution * 180.0f / PI * Mouse_Sensitivity * 1.2f * 2;
		   gimbal_control.Feedback_Speed.Pitch = 0; 
		   limit(gimbal_control.Gyro_Ref.Pitch, IMU_UP_limit, IMU_DOWN_limit);
		   gimbal_control.Mech_Ref.Pitch = Pitch_Motor->Data.one_to_four_data.Angle_DEG;
	   }else{
	       gimbal_control.Mech_Ref.Pitch -= remote_ctrl.Key_CH[2] * DR16_Rocker_Pitch_Resolution * 180.0f / PI * Mouse_Sensitivity * 1.2f * 1;
		   gimbal_control.Feedback_Speed.Pitch -= remote_ctrl.Key_CH[2] * DR16_Rocker_Pitch_Resolution * 1000.0f * Mouse_Sensitivity * 1.8f * 1;
		   limit(gimbal_control.Mech_Ref.Pitch, mch_up_limit, mch_down_limit);
		   gimbal_control.Gyro_Ref.Pitch = INS_Info.Pitch_Angle;
	   }
	   gimbal_control.Gyro_Ref.Yaw -= remote_ctrl.Key_CH[3] * DR16_Rocker_Yaw_Resolution * 180.0f / PI * Mouse_Sensitivity * 2.5;
	   gimbal_control.Feedback_Speed.Yaw -= remote_ctrl.Key_CH[3] * DR16_Rocker_Yaw_Resolution * 1000.0f * Mouse_Sensitivity * 0.01;
	   gimbal_control.Mech_Ref.Yaw = Yaw_Motor->Data.one_to_four_data.Angle_DEG;
	  #if   Yaw_Mid_Right < Yaw_Mid_Left	
	    if((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))
	  #elif Yaw_Mid_Right > Yaw_Mid_Left
	    if(((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle <= Yaw_Mid_Right)) || ((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  >= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))) 
		#endif
		gimbal_control.Mid_mode = FRONT;
	  else
		gimbal_control.Mid_mode = BACK;
	}else if(gimbal_control.mode == GIMBAL_AIM_MODE){
		gimbal_control.Pitch_mode = PITCH_GYRO;
		gimbal_control.Gyro_Ref.Pitch = -ReceiveVisionData.data.Ref_pitch;
		gimbal_control.Feedback_Speed.Pitch = 0; 
		limit(gimbal_control.Gyro_Ref.Pitch, IMU_UP_limit, IMU_DOWN_limit);
	    gimbal_control.Mech_Ref.Pitch = Pitch_Motor->Data.one_to_four_data.Angle_DEG;			
		if(ReceiveVisionData.data.Ref_yaw - INS_Info.Yaw_Angle < -240)
	   gimbal_control.Gyro_Ref.Yaw       = (INS_Info.YawRoundCount + 1) * 360.0f + ReceiveVisionData.data.Ref_yaw;
    else if(ReceiveVisionData.data.Ref_yaw - INS_Info.Yaw_Angle > 240) 
	   gimbal_control.Gyro_Ref.Yaw       = (INS_Info.YawRoundCount - 1) * 360.0f + ReceiveVisionData.data.Ref_yaw;
    else		
		 gimbal_control.Gyro_Ref.Yaw       = INS_Info.YawRoundCount * 360.0f + ReceiveVisionData.data.Ref_yaw;
	   gimbal_control.Feedback_Speed.Yaw = 0;
	   gimbal_control.Mech_Ref.Yaw       = Yaw_Motor->Data.one_to_four_data.Angle_DEG;  
	  #if   Yaw_Mid_Right < Yaw_Mid_Left	
	    if((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))
	  #elif Yaw_Mid_Right > Yaw_Mid_Left
	    if(((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle <= Yaw_Mid_Right)) || ((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  >= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))) 
		#endif
		gimbal_control.Mid_mode = FRONT;
	  else
		gimbal_control.Mid_mode = BACK;
	}else if(gimbal_control.mode == GIMBAL_MECH_MODE){
	    gimbal_control.Mech_Ref.Pitch += remote_ctrl.Key_CH[2] * DR16_Rocker_Pitch_Resolution * 180.0f / PI * Mouse_Sensitivity * 1.8f * 2;
		gimbal_control.Feedback_Speed.Pitch += remote_ctrl.Key_CH[2] * DR16_Rocker_Pitch_Resolution * 1000.0f * Mouse_Sensitivity * 1.8f * 2;
	    gimbal_control.Mech_Ref.Yaw -= remote_ctrl.Key_CH[3] * DR16_Rocker_Yaw_Resolution * 180.0f / PI * Mouse_Sensitivity * 8192.0f / 360.0f * 2;
		gimbal_control.Feedback_Speed.Yaw -= remote_ctrl.Key_CH[3] * DR16_Rocker_Yaw_Resolution * 1000.0f * Mouse_Sensitivity * 8192.0f / 360.0f * 2;
		gimbal_control.Gyro_Ref.Yaw   = INS_Info.Yaw_TolAngle;
		gimbal_control.Gyro_Ref.Pitch = INS_Info.Pitch_Angle;
	} else {
	    gimbal_control.Gyro_Ref.Yaw   = INS_Info.Yaw_TolAngle;
		gimbal_control.Gyro_Ref.Pitch = INS_Info.Pitch_Angle;
		gimbal_control.Mech_Ref.Yaw = Yaw_Motor->Data.one_to_four_data.Angle_DEG;
		gimbal_control.Mech_Ref.Pitch = Pitch_Motor->Data.one_to_four_data.Angle_DEG;
	}



		      /* 速度上限与加减速规划控制 */
	if (gimbal_control.chassis_mode != CHASSIS_ZERO_FORCE && gimbal_control.chassis_mode != CHASSIS_CHECK) {
		 Level_Gain = 2.0f;
	
		if(gimbal_control.chassis_mode == CHASSIS_FOLLOW)
		    planningVelocity.Omega = gimbal_control.rotate_speed / 1000.0f;
//		else
//		    planningVelocity.Omega = gimbal_control.rotate_speed / 1000.0f;
		if(gimbal_control.chassis_mode == CHASSIS_NORMAL && gimbal_control.mode == GIMBAL_GYRO_MODE) {
		     planningVelocity.Y  = (float )-remote_ctrl.Key_CH[0] * Level_Gain;
			 planningVelocity.Omega = 0;
		} 
		else
			planningVelocity.Y   = (float )-remote_ctrl.Key_CH[0] * Level_Gain;		
		planningVelocity.X = (float )-remote_ctrl.Key_CH[1] * Level_Gain*2;
	}else if(gimbal_control.chassis_mode == CHASSIS_CHECK){
	       planningVelocity.X = 0;
		   planningVelocity.Y = 0;
		   planningVelocity.Omega = -remote_ctrl.Key_CH[0]; 
	}
	    /* 速度规划 */
	if(gimbal_control.chassis_mode == CHASSIS_SPIN) {
		slope_X.Increase_Value  = 8.0f / 1000.0f;
		slope_Y.Increase_Value  = 6.0f / 1000.0f;
        slope_Omega.Increase_Value = 2.0f * PI / 1000.0f;
		slope_Omega.Decrease_Value = 2.0f * PI / 1000.0f;
	} else {                                
		Communication_Action_Tx.Key == 2 ? ( slope_X.Increase_Value  = 25.0f / 1000.0f)
		     : (slope_X.Increase_Value = 10.0f / 1000.0f);
		slope_Y.Increase_Value  = 8.0f / 1000.0f;
        slope_Omega.Increase_Value = 10.0f * PI / 1000.0f;
		slope_Omega.Decrease_Value = 5.0f * PI / 1000.0f;
	} 
	slope_X.Decrease_Value = 40.0f / 1000.0f;
	slope_Y.Decrease_Value = 20.0f / 1000.0f;                                                                                                     
	
	slpoeningVelocity.X = Slope_Calc(&slope_X, planningVelocity.X, slpoeningVelocity.X);
    slpoeningVelocity.Y = Slope_Calc(&slope_Y, planningVelocity.Y, slpoeningVelocity.Y);
    slpoeningVelocity.Omega = Slope_Calc(&slope_Omega, planningVelocity.Omega, slpoeningVelocity.Omega);
	
	static float sin_theta, cos_theta; // 利用YAW电机回传角度 求解底盘相对于云台的角度
	chassis_offset = (Yaw_Motor->Data.one_to_four_data.MechanicalAngle - Yaw_Mid_Front) / 1303.80f;
	sin_theta = arm_sin_f32(chassis_offset);
	cos_theta = arm_cos_f32(chassis_offset);
	
    send_data.vy  =  (slpoeningVelocity.Y * cos_theta - slpoeningVelocity.X * sin_theta) * 750;  // left_right_ref 
    send_data.vx  =  (slpoeningVelocity.Y * sin_theta + slpoeningVelocity.X * cos_theta) * 750;  // forward_back_ref
	send_data.rotate = slpoeningVelocity.Omega * 2000;
	
}


/**  键鼠控制  **/
static float mouse_key_shift = 1.0f, chassis_speed_K = 0.0f;
static int16_t CHASSIS_SPEED_CNT = 0;
void mouse_key_mode_update()
{
	static int tims;
    static uint8_t mouse_r_flag = 0;
	static uint16_t key_f_flag = 0,key_e_flag = 0;
	static Chassis_speed_s planningVelocity, slpoeningVelocity;
	
	if(remote_ctrl.key[KEY_PRESS].E && key_e_flag == 0)
	{
	if (shoot_control.mode ==  SHOOT_STOP)
			  shoot_control.mode = SHOOT_READY;
//		 else
//			 shoot_control.mode = SHOOT_STOP;
	   key_e_flag = 1;
	}
	if(remote_ctrl.key[KEY_PRESS].E == 0)
    	key_e_flag = 0;
//	if (remote_ctrl.mouse.press_r && mouse_r_flag == 0) {
//		if (shoot_control.mode ==  SHOOT_STOP)
//			  shoot_control.mode = SHOOT_READY;
//		 else
//			 shoot_control.mode = SHOOT_STOP;
//	   mouse_r_flag = 1;
//	}
//	if(remote_ctrl.mouse.press_r == 0)
//    	mouse_r_flag = 0;
if (remote_ctrl.mouse.press_r && mouse_r_flag == 0) {
		if (aim_open_flag == 0)
			  aim_open_flag =1;
		 else
			 aim_open_flag = 0;
	   mouse_r_flag = 1;
	}
	if(remote_ctrl.mouse.press_r == 0)
    	mouse_r_flag = 0;
    if(aim_open_flag ==1)
	{
	  if(INS_Info.ins_dog->state == Dog_Online && UsbDog->state == Dog_Online && ReceiveVisionData.data.dis >= 0.2)
		           gimbal_control.mode  = GIMBAL_AIM_MODE;
				else if(INS_Info.ins_dog->state == Dog_Online)
				   gimbal_control.mode  = GIMBAL_GYRO_MODE;
				else  
				   gimbal_control.mode  = 0;
	           if (shoot_control.mode ==  SHOOT_STOP)
			      shoot_control.mode = SHOOT_READY;
	}else {
	     if(INS_Info.ins_dog->state == Dog_Online)
				   gimbal_control.mode  = GIMBAL_GYRO_MODE;
		 else
				   gimbal_control.mode  = 0;
	}		
		// Ctrl 解限功率控制
	if (remote_ctrl.key[KEY_PRESS].Ctrl == 1 && Communication_Action_Tx.Key != 1) {
		Communication_Action_Tx.Key = 2;
	}

	// R:底盘模式
	if(gimbal_control.chassis_mode == CHASSIS_FOLLOW || gimbal_control.chassis_mode == CHASSIS_RISE || gimbal_control.chassis_mode == CHASSIS_NORMAL )
	{
//		if(remote_ctrl.key_count[KEY_PRESS][Key_Q]){
	   switch(remote_ctrl.key_count[KEY_PRESS][Key_Q] % 2){
		   case 1:
				   if(INS_Info.ins_dog->state == Dog_Online)
					 {
					   gimbal_control.chassis_mode = CHASSIS_RISE;
					   remote_ctrl.key_count[KEY_PRESS][Key_R] = 0;
					 }else
					    gimbal_control.chassis_mode =0;
					 break;
			 case 0:
				   if(INS_Info.ins_dog->state == Dog_Online && gimbal_control.mode != GIMBAL_AIM_MODE)
						 gimbal_control.chassis_mode = CHASSIS_FOLLOW;
					else{	 			
					 gimbal_control.chassis_mode = CHASSIS_NORMAL;
					}
					 break;
			 default:
           mousekey_GimbalChassis_default();
           break;			 
		 }
//	 }else
//		      mousekey_GimbalChassis_default();
	}
  if(gimbal_control.chassis_mode == CHASSIS_FOLLOW || gimbal_control.chassis_mode == CHASSIS_SPIN || gimbal_control.chassis_mode == CHASSIS_NORMAL || gimbal_control.chassis_mode == CHASSIS_ZERO_FORCE){	
//		if(remote_ctrl.key_count[KEY_PRESS][Key_R]) {
			switch (remote_ctrl.key_count[KEY_PRESS][Key_R] % 2) {
			case 1:
				if(INS_Info.ins_dog->state == Dog_Online)
				{
						gimbal_control.chassis_mode = CHASSIS_SPIN;
					  remote_ctrl.key_count[KEY_PRESS][Key_Q] = 0;
				}
				else
						gimbal_control.chassis_mode = 0;
				break;
			case 0:
				if(INS_Info.ins_dog->state == Dog_Online && gimbal_control.mode != GIMBAL_AIM_MODE) {
					gimbal_control.chassis_mode = CHASSIS_FOLLOW;
				} else {
					gimbal_control.rotate_speed = 0;
					gimbal_control.chassis_mode = CHASSIS_NORMAL;
				}
				break;
			default :
				mousekey_GimbalChassis_default();
				break;
			}
//		} else 	
//			mousekey_GimbalChassis_default();
	}
	
	
	if(remote_ctrl.key[KEY_PRESS].Z) {
		soft_reset ++;
		if(soft_reset >= 100)
			Communication_Action_Tx.Key = 1;
	} else {
		soft_reset = 0;
		Communication_Action_Tx.Key = 0;
	}
	
	    /** 速度上限与加减速规划控制 **/
	if (gimbal_control.chassis_mode != CHASSIS_ZERO_FORCE) {
		Level_Gain = 2.0f;
	    /** 计算底盘旋转速度 **/
		(gimbal_control.chassis_mode == CHASSIS_FOLLOW || gimbal_control.chassis_mode == CHASSIS_RISE) ? ( planningVelocity.Omega = gimbal_control.rotate_speed/2000.0f)
								 : ( planningVelocity.Omega = gimbal_control.rotate_speed * mouse_key_shift/2000.0f);
		/** 水平速度增益 **/ 
		if(remote_ctrl.key[KEY_PRESS].W || remote_ctrl.key[KEY_PRESS].S) {
			CHASSIS_SPEED_CNT++;
			if(CHASSIS_SPEED_CNT >= 100) {
			    remote_ctrl.key[KEY_PRESS].Shift ? (chassis_speed_K += 0.075f)
				  : (chassis_speed_K += 0.030f);
				CHASSIS_SPEED_CNT = 0;
			}
	    } else {
			CHASSIS_SPEED_CNT = 0;
	        chassis_speed_K = 0.0f;
		}
	    limit(chassis_speed_K, 0.3, 0.0);

		/** 平移速度计算 **/
		planningVelocity.Y = (float )( remote_ctrl.key[KEY_PRESS].A - remote_ctrl.key[KEY_PRESS].D ) * (Level_Gain+chassis_speed_K)* mouse_key_shift;
	    planningVelocity.X = (float )( remote_ctrl.key[KEY_PRESS].S - remote_ctrl.key[KEY_PRESS].W ) * (Level_Gain+chassis_speed_K) * mouse_key_shift;
		/** 小陀螺时平移速度削减 **/
	    if(gimbal_control.chassis_mode == CHASSIS_SPIN && fabs(planningVelocity.Y) + fabs(planningVelocity.X) > 600) {
			planningVelocity.Y *= 1.4f;
			planningVelocity.X *= 1.4f;
			planningVelocity.Omega *= 0.5f;
		}
	}
				/** shift加速 长按 **/
	if (remote_ctrl.key[KEY_PRESS].Shift) {
		send_data.Shift_flag = 1;
		if(gimbal_control.chassis_mode == CHASSIS_SPIN) {
		    planningVelocity.X *= 1.2f;
		    planningVelocity.Y *= 1.2f;
		    planningVelocity.Omega *= 1.6f;
		} else {
		    planningVelocity.X *= 1.8f;
		    planningVelocity.Y *= 1.4f;
		    planningVelocity.Omega *= 0.8f;
		}
	}
	else 
		send_data.Shift_flag = 0;
	
	    /* 速度规划 */
	if(gimbal_control.chassis_mode == CHASSIS_SPIN) {
		slope_X.Increase_Value  = 12.0f / 1000.0f;
		slope_Y.Increase_Value  = 12.0f / 1000.0f;
        slope_Omega.Increase_Value = 6.0f * PI / 1000.0f;
		slope_Omega.Decrease_Value = 8.0f * PI / 1000.0f;
	} else {                                
		Communication_Action_Tx.Key == 2 ? ( slope_X.Increase_Value  = 25.0f / 1000.0f)
		     : (slope_X.Increase_Value = 12.0f / 1000.0f);
		slope_Y.Increase_Value  = 10.0f / 1000.0f;
        slope_Omega.Increase_Value = 10.0f * PI / 1000.0f;
		slope_Omega.Decrease_Value = 10.0f * PI / 1000.0f;
	} 
	slope_X.Decrease_Value = 40.0f / 1000.0f;
	slope_Y.Decrease_Value = 20.0f / 1000.0f;
	
	slpoeningVelocity.X = Slope_Calc(&slope_X, planningVelocity.X, slpoeningVelocity.X);
    slpoeningVelocity.Y = Slope_Calc(&slope_Y, planningVelocity.Y, slpoeningVelocity.Y);
	if(remote_ctrl.key[KEY_PRESS].Ctrl && shoot_control.mode != SHOOT_STOP)
		slpoeningVelocity.Omega = 0;
    else 
		slpoeningVelocity.Omega = Slope_Calc(&slope_Omega, planningVelocity.Omega, slpoeningVelocity.Omega);

	static float sin_theta, cos_theta; // 利用YAW电机回传角度 求解底盘相对于云台的角度
	chassis_offset = (Yaw_Motor->Data.one_to_four_data.MechanicalAngle - Yaw_Mid_Front) / 1303.80f;
	sin_theta = arm_sin_f32(chassis_offset);
	cos_theta = arm_cos_f32(chassis_offset);
	
    send_data.vy  =  (slpoeningVelocity.Y * cos_theta - slpoeningVelocity.X * sin_theta) * 1000;  // left_right_ref 
    send_data.vx  =  (slpoeningVelocity.Y * sin_theta + slpoeningVelocity.X * cos_theta) * 1500;  // forward_back_ref
	send_data.rotate = slpoeningVelocity.Omega * 2000;

    /* 陀螺仪模式 */
	if((shoot_control.mode == SHOOT_READY || shoot_control.mode == SHOOT_NORMAL) && gimbal_control.mode != GIMBAL_AIM_MODE)
	{
		if(remote_ctrl.mouse.press_l == 1)
		{
		  shoot_control.mode = SHOOT_NORMAL;
		  shoot_control.bullet_mode = BULLET_SINGLE;
		}else{
		  shoot_control.mode = SHOOT_READY;
		  Add_Angle_Flag =1;
		}
	}else if((shoot_control.mode == SHOOT_READY || shoot_control.mode == SHOOT_NORMAL) && gimbal_control.mode == GIMBAL_AIM_MODE)
    { 
		if(ReceiveVisionData.data.FireFlag ==1 && remote_ctrl.mouse.press_l ==1 )
		{
		 shoot_control.mode = SHOOT_NORMAL;
//		 shoot_control.bullet_mode = BULLET_SINGLE;
			tims ++;
			if(tims >50)
			{
			  Add_Angle_Flag =1;
			  tims = 0;
			}
		}else
		{
		 shoot_control.mode = SHOOT_READY;
//		 Add_Angle_Flag =1;
		}			
	}else
	    shoot_control.mode = SHOOT_READY;
	
	if(gimbal_control.mode == GIMBAL_GYRO_MODE){
	    gimbal_control.Gyro_Ref.Yaw -= remote_ctrl.Mouse_Ch[0] * Mouse_Sensitivity * 2.5f;
		gimbal_control.Feedback_Speed.Yaw = -remote_ctrl.Mouse_Ch[0] * Mouse_Sensitivity*2.5f;
	    
		gimbal_control.Pitch_mode = PITCH_MECH;
//	     gimbal_control.Pitch_mode = PITCH_GYRO;	
	    if(gimbal_control.Pitch_mode == PITCH_GYRO){
		   gimbal_control.Gyro_Ref.Pitch += remote_ctrl.Mouse_Ch[1] * Mouse_Sensitivity * 0.8f;
	       gimbal_control.Feedback_Speed.Pitch += remote_ctrl.Mouse_Ch[0] * Mouse_Sensitivity*0.5f;
		   limit(gimbal_control.Gyro_Ref.Pitch, IMU_UP_limit, IMU_DOWN_limit);
		   gimbal_control.Mech_Ref.Pitch = Pitch_Motor->Data.one_to_four_data.Angle_DEG;
		}else if(gimbal_control.Pitch_mode == PITCH_MECH){
		  	gimbal_control.Mech_Ref.Pitch -= remote_ctrl.Mouse_Ch[1] * DR16_Rocker_Pitch_Resolution * 180.0f / PI * Mouse_Sensitivity * 6.0f;
			gimbal_control.Feedback_Speed.Pitch = 0;		
			limit(gimbal_control.Mech_Ref.Pitch, mch_up_limit, mch_down_limit);
            gimbal_control.Gyro_Ref.Pitch = INS_Info.Pitch_Angle;          
		}
#if   Yaw_Mid_Right < Yaw_Mid_Left	
	    if((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))
#elif Yaw_Mid_Right > Yaw_Mid_Left
	    if(((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle <= Yaw_Mid_Right)) || ((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  >= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))) 
#endif
		gimbal_control.Mid_mode = FRONT;
	  else
		gimbal_control.Mid_mode = BACK;
	} else if(gimbal_control.mode == GIMBAL_AIM_MODE){
		gimbal_control.Pitch_mode = PITCH_GYRO;
		gimbal_control.Gyro_Ref.Pitch = -ReceiveVisionData.data.Ref_pitch;
		gimbal_control.Feedback_Speed.Pitch = 0; 
		limit(gimbal_control.Gyro_Ref.Pitch, IMU_UP_limit, IMU_DOWN_limit);
	    gimbal_control.Mech_Ref.Pitch = Pitch_Motor->Data.one_to_four_data.Angle_DEG; 
    if(ReceiveVisionData.data.Ref_yaw - INS_Info.Yaw_Angle < -240)
	   gimbal_control.Gyro_Ref.Yaw       = (INS_Info.YawRoundCount + 1) * 360.0f + ReceiveVisionData.data.Ref_yaw;
    else if(ReceiveVisionData.data.Ref_yaw - INS_Info.Yaw_Angle > 240) 
	   gimbal_control.Gyro_Ref.Yaw       = (INS_Info.YawRoundCount - 1) * 360.0f + ReceiveVisionData.data.Ref_yaw;
    else		
		 gimbal_control.Gyro_Ref.Yaw       = INS_Info.YawRoundCount * 360.0f + ReceiveVisionData.data.Ref_yaw;		      
	   gimbal_control.Feedback_Speed.Yaw = 0;
	   gimbal_control.Mech_Ref.Yaw       = Pitch_Motor->Data.one_to_four_data.Angle_DEG;  
	  #if   Yaw_Mid_Right < Yaw_Mid_Left	
	    if((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))
	  #elif Yaw_Mid_Right > Yaw_Mid_Left
	    if(((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  <= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle <= Yaw_Mid_Right)) || ((Yaw_Motor->Data.one_to_four_data.MechanicalAngle  >= Yaw_Mid_Left) && (Yaw_Motor->Data.one_to_four_data.MechanicalAngle >= Yaw_Mid_Right))) 
		#endif
		gimbal_control.Mid_mode = FRONT;
	  else
		gimbal_control.Mid_mode = BACK;
	}else {
	    gimbal_control.Gyro_Ref.Yaw   = INS_Info.Yaw_TolAngle;
		  gimbal_control.Gyro_Ref.Pitch = INS_Info.Pitch_Angle;
		  gimbal_control.Mech_Ref.Yaw   = Yaw_Motor->Data.one_to_four_data.Angle_DEG;
		  gimbal_control.Mech_Ref.Pitch = Pitch_Motor->Data.one_to_four_data.Angle_DEG;
	}
	
		// F: 快速转头 点按
	if (remote_ctrl.key[KEY_PRESS].F == 1 && key_f_flag == 0) {
		if (gimbal_control.Mid_mode == FRONT )
			 gimbal_control.Mid_mode = BACK;
		else gimbal_control.Mid_mode = FRONT;
		key_f_flag = 1;
		gimbal_control.Gyro_Ref.Yaw += 180.0f;
	}
	if(key_f_flag) {
		key_f_flag ++;
		if(gimbal_control.chassis_mode == CHASSIS_FOLLOW)
			send_data.rotate = 0;
		if(remote_ctrl.key[KEY_PRESS].F == 0 && key_f_flag >= 800)
			 key_f_flag = 0;
	}

 }	

int Pitch_initialangle; 
void Mid_mode_update()
{
	cnt_pitch++;
	if(cnt_pitch == 1)
		Pitch_initialangle = Pitch_Motor->Data.one_to_four_data.Angle_DEG;
	if(Pitch_initialangle >100)
	{
	 gimbal_control.Mid_Ref.Pitch = Pitch_Mid;
     mch_up_limit = MCH_UP_limit;
	 mch_down_limit = MCH_DOWN_limit; 
	}
	else{
	 gimbal_control.Mid_Ref.Pitch = Pitch_Mid - 360;
     mch_up_limit = MCH_UP_limit - 360;
	 mch_down_limit = MCH_DOWN_limit - 360;
	}
	if(mid_flag ==0)
	{	
	 if(gimbal_control.Mid_mode == FRONT )
        gimbal_control.Mid_Ref.Yaw = QuickCentering(Yaw_Motor->Data.one_to_four_data.MechanicalAngle,Yaw_Mid_Front) + 8192*Yaw_Motor->Data.one_to_four_data.round;
     else
        gimbal_control.Mid_Ref.Yaw= QuickCentering(Yaw_Motor->Data.one_to_four_data.MechanicalAngle,Yaw_Mid_Back)  + 8192*Yaw_Motor->Data.one_to_four_data.round;
      mid_flag =1;
	}
	  gimbal_control.Gyro_Ref.Yaw = INS_Info.Yaw_TolAngle;
	  gimbal_control.Gyro_Ref.Pitch = INS_Info.Pitch_Angle;
      gimbal_control.Mech_Ref.Yaw = Yaw_Motor->Data.one_to_four_data.Angle_DEG;
      gimbal_control.Mech_Ref.Pitch = Pitch_Motor->Data.one_to_four_data.Angle_DEG;	
}
void mousekey_GimbalChassis_default()
{
    gimbal_control.mode =  GIMBAL_ZERO_FORCE;
    gimbal_control.chassis_mode = CHASSIS_ZERO_FORCE;
}


