
#include "DM_Motor.h"

static uint8_t normal_idx = 0;
static float uint_to_float(int X_int, float X_min, float X_max, int Bits);

static int float_to_uint(float x, float x_min, float x_max, int bits);
static DM_Motor_Instance *dm_motor_instance_Normal[DM_MOTOR_CNT];


/**
  * @brief  Transmit enable disable save zero position Command to DM motor 
  * @param  *FDCAN_TxFrame£ºpointer to the FDCAN_TxFrame_TypeDef.
  * @param  *DM_Motor£ºpointer to the DM_Motor
  * @param  CMD£ºTransmit Command  (DJI_Motor_Type_e)
  * @retval None
  */
//void DM_Motor_Command(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame,DM_Motor_Instance *DM_Motor,uint8_t CMD){

//	 FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.RxIdentifier;
//  	
//	 FDCAN_TxFrame->Data[0] = 0xFF;
//     FDCAN_TxFrame->Data[1] = 0xFF;
// 	 FDCAN_TxFrame->Data[2] = 0xFF;
//	 FDCAN_TxFrame->Data[3] = 0xFF;
//	 FDCAN_TxFrame->Data[4] = 0xFF;
//	 FDCAN_TxFrame->Data[5] = 0xFF;
//	 FDCAN_TxFrame->Data[6] = 0xFF;
//	
//	 switch(CMD){
//		 
//		  case Motor_Enable :
//	        FDCAN_TxFrame->Data[7] = 0xFC; 
//	    break;
//      
//			case Motor_Disable :
//	        FDCAN_TxFrame->Data[7] = 0xFD; 
//      break;
//      
//			case Motor_Save_Zero_Position :
//	        FDCAN_TxFrame->Data[7] = 0xFE; 
//			break;
//			
//			default:
//	    break;   
//	}
//	
//   USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);

//}
void DM_Motor_Command(DM_Motor_Instance *DM_Motor,uint8_t CMD){
     FDCAN_TxFrame_TypeDef *FDCAN_TxFrame;
	if(DM_Motor->FDCANFrame.hcan == &hfdcan1) FDCAN_TxFrame = &FDCAN1_TxFrame;
	if(DM_Motor->FDCANFrame.hcan == &hfdcan2) FDCAN_TxFrame = &FDCAN2_TxFrame;
	if(DM_Motor->FDCANFrame.hcan == &hfdcan3) FDCAN_TxFrame = &FDCAN3_TxFrame;
	
	 FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier;
  	
	 FDCAN_TxFrame->Data[0] = 0xFF;
     FDCAN_TxFrame->Data[1] = 0xFF;
 	 FDCAN_TxFrame->Data[2] = 0xFF;
	 FDCAN_TxFrame->Data[3] = 0xFF;
	 FDCAN_TxFrame->Data[4] = 0xFF;
	 FDCAN_TxFrame->Data[5] = 0xFF;
	 FDCAN_TxFrame->Data[6] = 0xFF;
	
	 switch(CMD){
		 
		  case Motor_Enable :
	        FDCAN_TxFrame->Data[7] = 0xFC; 
	    break;
      
			case Motor_Disable :
	        FDCAN_TxFrame->Data[7] = 0xFD; 
      break;
      
			case Motor_Save_Zero_Position :
	        FDCAN_TxFrame->Data[7] = 0xFE; 
			break;
			
			default:
	    break;   
	}
	
   USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);

}
void DMMotorStop(void *id)
{
	DM_Motor_Instance *motor = (DM_Motor_Instance *)id;
//	if(motor->FDCANFrame.hcan==&hfdcan1)DM_Motor_Command(&FDCAN1_TxFrame,motor,Motor_Disable);
//	if(motor->FDCANFrame.hcan==&hfdcan2)DM_Motor_Command(&FDCAN2_TxFrame,motor,Motor_Disable);
//    if(motor->FDCANFrame.hcan==&hfdcan3)DM_Motor_Command(&FDCAN3_TxFrame,motor,Motor_Disable);
	if(motor->FDCANFrame.hcan==&hfdcan1)DM_Motor_Command(motor,Motor_Disable);
	if(motor->FDCANFrame.hcan==&hfdcan2)DM_Motor_Command(motor,Motor_Disable);
    if(motor->FDCANFrame.hcan==&hfdcan3)DM_Motor_Command(motor,Motor_Disable);
    motor->stop_flag = MOTOR_STOP;
}

void DMMotorEnable(DM_Motor_Instance *motor)
{
//	if(motor->FDCANFrame.hcan==&hfdcan1)DM_Motor_Command(&FDCAN1_TxFrame,motor,Motor_Enable);
//	if(motor->FDCANFrame.hcan==&hfdcan2)DM_Motor_Command(&FDCAN2_TxFrame,motor,Motor_Enable);
//    if(motor->FDCANFrame.hcan==&hfdcan3)DM_Motor_Command(&FDCAN3_TxFrame,motor,Motor_Enable);
	if(motor->FDCANFrame.hcan==&hfdcan1)DM_Motor_Command(motor,Motor_Enable);
	if(motor->FDCANFrame.hcan==&hfdcan2)DM_Motor_Command(motor,Motor_Enable);
    if(motor->FDCANFrame.hcan==&hfdcan3)DM_Motor_Command(motor,Motor_Enable);
	
    motor->stop_flag = MOTOR_ENALBED;
}
void DMMotorDisable(DM_Motor_Instance *motor)
{
//	if(motor->FDCANFrame.hcan==&hfdcan1)DM_Motor_Command(&FDCAN1_TxFrame,motor,Motor_Enable);
//	if(motor->FDCANFrame.hcan==&hfdcan2)DM_Motor_Command(&FDCAN2_TxFrame,motor,Motor_Enable);
//    if(motor->FDCANFrame.hcan==&hfdcan3)DM_Motor_Command(&FDCAN3_TxFrame,motor,Motor_Enable);
	if(motor->FDCANFrame.hcan==&hfdcan1)DM_Motor_Command(motor,Motor_Disable);
	if(motor->FDCANFrame.hcan==&hfdcan2)DM_Motor_Command(motor,Motor_Disable);
    if(motor->FDCANFrame.hcan==&hfdcan3)DM_Motor_Command(motor,Motor_Disable);
	
    motor->stop_flag = MOTOR_STOP;
}
/**
  * @brief  CAN Transmit DM motor Information
  * @param  *FDCAN_TxFrame  pointer to the FDCAN_TxFrame_TypeDef.
  * @param  *DM_Motor  pointer to the DM_Motor
  * @param  Postion Velocity KP KD Torgue: Target
  * @retval None
  */
void DM_Motor_CAN_TxMessage(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame,DM_Motor_Instance *DM_Motor,float Postion, float Velocity, float KP, float KD, float Torque){
	
   if(DM_Motor->Control_Mode == MIT){
		 
		 uint16_t Postion_Tmp,Velocity_Tmp,Torque_Tmp,KP_Tmp,KD_Tmp;
		 
		 Postion_Tmp  =  float_to_uint(Postion, -DM_Motor->Param_Range.P_MAX,DM_Motor->Param_Range.P_MAX,16) ;
		 Velocity_Tmp =  float_to_uint(Velocity,-DM_Motor->Param_Range.V_MAX,DM_Motor->Param_Range.V_MAX,12);
		 Torque_Tmp   =  float_to_uint(Torque,  -DM_Motor->Param_Range.T_MAX,DM_Motor->Param_Range.T_MAX,12);
		 KP_Tmp = float_to_uint(KP,0,500,12);
		 KD_Tmp = float_to_uint(KD,0,5,12);
		
		 FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier;
		 
		 FDCAN_TxFrame->Data[0] = (uint8_t)(Postion_Tmp>>8);
		 FDCAN_TxFrame->Data[1] = (uint8_t)(Postion_Tmp);
		 FDCAN_TxFrame->Data[2] = (uint8_t)(Velocity_Tmp>>4);
		 FDCAN_TxFrame->Data[3] = (uint8_t)((Velocity_Tmp&0x0F)<<4) | (uint8_t)(KP_Tmp>>8);
		 FDCAN_TxFrame->Data[4] = (uint8_t)(KP_Tmp);
		 FDCAN_TxFrame->Data[5] = (uint8_t)(KD_Tmp>>4);
		 FDCAN_TxFrame->Data[6] = (uint8_t)((KD_Tmp&0x0F)<<4) | (uint8_t)(Torque_Tmp>>8);
		 FDCAN_TxFrame->Data[7] = (uint8_t)(Torque_Tmp);

	}else if(DM_Motor->Control_Mode == POSITION_VELOCITY){

		
		 uint8_t *Postion_Tmp,*Velocity_Tmp;
		
		 Postion_Tmp  = (uint8_t*) & Postion;
		 Velocity_Tmp = (uint8_t*) & Velocity;
		
	   FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier + 0x100;
		
		 FDCAN_TxFrame->Data[0] = *(Postion_Tmp);
		 FDCAN_TxFrame->Data[1] = *(Postion_Tmp + 1);
		 FDCAN_TxFrame->Data[2] = *(Postion_Tmp + 2);
		 FDCAN_TxFrame->Data[3] = *(Postion_Tmp + 3);
	     FDCAN_TxFrame->Data[4] = *(Velocity_Tmp);
		 FDCAN_TxFrame->Data[5] = *(Velocity_Tmp + 1);
		 FDCAN_TxFrame->Data[6] = *(Velocity_Tmp + 2);
		 FDCAN_TxFrame->Data[7] = *(Velocity_Tmp + 3);
		
	}else if(DM_Motor->Control_Mode == VELOCITY){
	
	  uint8_t *Velocity_Tmp;
		Velocity_Tmp = (uint8_t*) & Velocity;
		
    FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier + 0x200;
		
		FDCAN_TxFrame->Data[0] = *(Velocity_Tmp);
		FDCAN_TxFrame->Data[1] = *(Velocity_Tmp + 1);
		FDCAN_TxFrame->Data[2] = *(Velocity_Tmp + 2);
		FDCAN_TxFrame->Data[3] = *(Velocity_Tmp + 3);
		FDCAN_TxFrame->Data[4] = 0;
 		FDCAN_TxFrame->Data[5] = 0;
		FDCAN_TxFrame->Data[6] = 0;
		FDCAN_TxFrame->Data[7] = 0;
	}
	 
	  USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);
}
void DM_Motor1_4_CAN_TxMessage(DM_Motor_Instance* DM_Motor,int16_t *txbuffer)
{
    FDCAN_TxFrame_TypeDef *FDCAN_TxFrame;
	if(DM_Motor->FDCANFrame.hcan == &hfdcan1) FDCAN_TxFrame = &FDCAN1_TxFrame;
	if(DM_Motor->FDCANFrame.hcan == &hfdcan2) FDCAN_TxFrame = &FDCAN2_TxFrame;
	if(DM_Motor->FDCANFrame.hcan == &hfdcan3) FDCAN_TxFrame = &FDCAN3_TxFrame;
	
    FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier;
	
    FDCAN_TxFrame->Data[0] = txbuffer[0];	
    FDCAN_TxFrame->Data[1] = txbuffer[0]>>8;	
    FDCAN_TxFrame->Data[2] = txbuffer[1];	
    FDCAN_TxFrame->Data[3] = txbuffer[1]>>8;
	FDCAN_TxFrame->Data[4] = txbuffer[2];	
    FDCAN_TxFrame->Data[5] = txbuffer[2]>>8;	
    FDCAN_TxFrame->Data[6] = txbuffer[3];	
    FDCAN_TxFrame->Data[7] = txbuffer[3]>>8;
    USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);
}
//------------------------------------------------------------------------------

DM_Motor_Instance* DM_Motor_Init(DM_Motor_Info_Typedef* _config)
{
    DM_Motor_Instance *instance = (DM_Motor_Instance *)RMLIB_MALLOC(sizeof(DM_Motor_Instance));
	memset(instance, 0, sizeof(DM_Motor_Instance));
	instance ->type         = _config ->type ;
	instance ->Control_Mode = _config ->Control_Mode;
	instance ->FDCANFrame.hcan =_config->FDCANFrame.hcan;
	instance ->FDCANFrame.TxIdentifier = _config->FDCANFrame.TxIdentifier;
	instance ->FDCANFrame.RxIdentifier = _config ->FDCANFrame.RxIdentifier;
    _config  ->DMMotor_Dog_Init.watch_callback =DMMotorStop;
	_config  ->DMMotor_Dog_Init.Max_num        = 5;
	_config  ->DMMotor_Dog_Init.owner_id       = instance;
	instance->watchdog = WatchDog_Init(_config->DMMotor_Dog_Init); // ×¢²á¿´ÃÅ¹·
	
	dm_motor_instance_Normal[normal_idx++] = instance;
    DMMotorEnable(instance);
	return instance;
}

/**
  * @brief  Update the DM_Motor Information
  * @param  Identifier:  pointer to the specifies the standard identifier.
  * @param  Rx_Buf:  pointer to the can receive data
  * @param  DM_Motor: pointer to a DM_Motor_Info_Typedef structure that contains the information of DM_Motor
  * @retval None
  */
static int DM_addround_flag =0;
void DM_Motor_Info_Update(uint32_t *Identifier,uint8_t *Rx_Buf,DM_Motor_Instance *DM_Motor)
{
	 
	if(*Identifier != DM_Motor->FDCANFrame.RxIdentifier) return;
	if(DM_Motor ->Control_Mode == Mode_1_4)
	{   
		DM_Motor ->Data.one_to_four_data.Last_MechanicalAngle = DM_Motor ->Data.one_to_four_data.MechanicalAngle;
	    DM_Motor ->Data.one_to_four_data.MechanicalAngle = ((uint16_t)Rx_Buf[0]) << 8 | Rx_Buf[1];
        DM_Motor ->Data.one_to_four_data.Speed          =   (int16_t)(Rx_Buf[2] << 8 | Rx_Buf[3]) / 100.0f;
        DM_Motor ->Data.one_to_four_data.TorqueCurrent  =   (int16_t)(Rx_Buf[4] << 8 | Rx_Buf[5]) / 1000.0f;
		DM_Motor ->Data.one_to_four_data.Mos_temperature=   (int16_t)(Rx_Buf[6]);
		DM_Motor ->Data.one_to_four_data.ERROR_Handle   =   (int16_t)(Rx_Buf[7]);
		
	   int16_t diff = DM_Motor ->Data.one_to_four_data.MechanicalAngle - DM_Motor ->Data.one_to_four_data.Last_MechanicalAngle;
    if(diff != DM_Motor ->Data.one_to_four_data.MechanicalAngle)
        DM_addround_flag = 1;
    if(DM_addround_flag == 1) {
		if (diff > 4000)
			DM_Motor ->Data.one_to_four_data.round --;
		else if (diff < -4000)
			DM_Motor ->Data.one_to_four_data.round ++;
	}
       DM_Motor ->Data.one_to_four_data.Continuous_Mechanical_angle = DM_Motor ->Data.one_to_four_data.MechanicalAngle + DM_Motor ->Data.one_to_four_data.round * 8192;
	   DM_Motor ->Data.one_to_four_data.Angle = DM_Motor ->Data.one_to_four_data.MechanicalAngle * 0.0439453125f;
       DM_Motor ->Data.one_to_four_data.Angle_DEG = DM_Motor ->Data.one_to_four_data.Continuous_Mechanical_angle * 0.0439453125f;
	   DM_Motor ->Data.one_to_four_data.SpeedFilter =  (1.0f - DMMOTOR_SPEED_SMOOTH_COEF) *  DM_Motor ->Data.one_to_four_data.SpeedFilter +
                           DMMOTOR_SPEED_SMOOTH_COEF * (float)( DM_Motor ->Data.one_to_four_data.Speed);
       DM_Motor ->Data.one_to_four_data.CurrentFilter = (1.0f - DMMOTOR_CURRENT_SMOOTH_COEF) *  DM_Motor ->Data.one_to_four_data.CurrentFilter +
                            DMMOTOR_CURRENT_SMOOTH_COEF * (float)( DM_Motor ->Data.one_to_four_data.TorqueCurrent);	
	if(DM_Motor->Data.one_to_four_data.TorqueCurrent>30000 && DM_Motor->Data.one_to_four_data.TorqueCurrent <-30000) DMMotorDisable(DM_Motor);  
	}else 
    {	  
	    DM_Motor->Data.Normal_Data.State = Rx_Buf[0]>>4;
		DM_Motor->Data.Normal_Data.P_int = ((uint16_t)(Rx_Buf[1]) <<8) | ((uint16_t)(Rx_Buf[2]));
		DM_Motor->Data.Normal_Data.V_int = ((uint16_t)(Rx_Buf[3]) <<4) | ((uint16_t)(Rx_Buf[4])>>4);
		DM_Motor->Data.Normal_Data.T_int = ((uint16_t)(Rx_Buf[4]&0xF) <<8) | ((uint16_t)(Rx_Buf[5]));
		DM_Motor->Data.Normal_Data.Torque=  uint_to_float(DM_Motor->Data.Normal_Data.T_int,-DM_Motor->Param_Range.T_MAX,DM_Motor->Param_Range.T_MAX,12);
		DM_Motor->Data.Normal_Data.Position=uint_to_float(DM_Motor->Data.Normal_Data.P_int,-DM_Motor->Param_Range.P_MAX,DM_Motor->Param_Range.P_MAX,16);
        DM_Motor->Data.Normal_Data.Velocity=uint_to_float(DM_Motor->Data.Normal_Data.V_int,-DM_Motor->Param_Range.V_MAX,DM_Motor->Param_Range.V_MAX,12);

        DM_Motor->Data.Normal_Data.Temperature_MOS   = (float)(Rx_Buf[6]);
		DM_Motor->Data.Normal_Data.Temperature_Rotor = (float)(Rx_Buf[7]);
		if(DM_Motor->Data.Normal_Data.Velocity >10000 && DM_Motor->Data.Normal_Data.Velocity < -10000 )     DMMotorDisable(DM_Motor);
	}
     Feed_Dog(DM_Motor->watchdog);
}
//------------------------------------------------------------------------------	
	
static float uint_to_float(int X_int, float X_min, float X_max, int Bits){
	
    float span = X_max - X_min;
    float offset = X_min;
    return ((float)X_int)*span/((float)((1<<Bits)-1)) + offset;
}

static int float_to_uint(float x, float x_min, float x_max, int bits){
	
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}




