
#include "DJI_Motor.h"
static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
static DJI_Motor_Instance *motor_instance[DJI_MOTOR_CNT] = {NULL};  // motor_instances用于存放DJIMotor_Instance*类型的指向电机实体的指针，在每个电机初始化时被填充



void DJIMotorStop(void *id)
{
	DJI_Motor_Instance *motor = (DJI_Motor_Instance *)id;
    motor->stop_flag = MOTOR_STOP;
}
/* 使能电机 */
void DJIMotorEnable(DJI_Motor_Instance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}
/* 关闭电机 */
void DJIMotorClose(DJI_Motor_Instance *motor )
   {	
    motor->stop_flag = MOTOR_CLOSE;
}
/*电机初始化*/
DJI_Motor_Instance* DJI_Motor_Init(DJI_Motor_Info_Typedef* _config)
{    
    DJI_Motor_Instance *instance = (DJI_Motor_Instance *)RMLIB_MALLOC(sizeof(DJI_Motor_Instance));
    memset(instance, 0, sizeof(DJI_Motor_Instance));
    instance ->Type =_config ->Type ;
	instance ->FDCANFrame.hcan =_config ->FDCANFrame.hcan;
	instance ->FDCANFrame.TxIdentifier = _config->FDCANFrame.TxIdentifier;
	instance ->FDCANFrame.RxIdentifier =_config->FDCANFrame.RxIdentifier ;
	_config ->DJIMotor_Dog_Init.watch_callback =DJIMotorStop;
	_config->DJIMotor_Dog_Init.Max_num        = 5;
	_config->DJIMotor_Dog_Init.owner_id       = instance;
	instance->watchdog = WatchDog_Init(_config->DJIMotor_Dog_Init); // 注册看门狗
     
	motor_instance[idx++] = instance;
	DJIMotorEnable(instance);
	return instance;
}
/**
  * @brief  float loop constrain
  * @param  Input    the specified variables
  * @param  minValue minimum number of the specified variables
  * @param  maxValue maximum number of the specified variables
  * @retval variables
  */
float F_Loop_Constrain(float Input, float Min_Value, float Max_Value)
{
  if (Max_Value < Min_Value)
  {
    return Input;
  }
  
  float len = Max_Value - Min_Value;    

  if (Input > Max_Value)
  {
      do{
          Input -= len;
      }while (Input > Max_Value);
  }
  else if (Input < Min_Value)
  {
      do{
          Input += len;
      }while (Input < Min_Value);
  }
  return Input;
}


//void DJI_Motor_CAN_TxMessage(DJI_Motor_Info_Typedef *DJI_Motor,int16_t *txbuffer)
//{  
//   FDCAN_TxFrame_TypeDef *FDCAN_TxFrame;
//   if(DJI_Motor->FDCANFrame.hcan == &hfdcan1) FDCAN_TxFrame = &FDCAN1_TxFrame;
//   if(DJI_Motor->FDCANFrame.hcan == &hfdcan2) FDCAN_TxFrame = &FDCAN2_TxFrame;
//   if(DJI_Motor->FDCANFrame.hcan == &hfdcan3) FDCAN_TxFrame = &FDCAN3_TxFrame;
//	
//   FDCAN_TxFrame->Header.Identifier = DJI_Motor->FDCANFrame.TxIdentifier;
//	
//	
//   FDCAN_TxFrame->Data[0] = txbuffer[0]>>8;	
//   FDCAN_TxFrame->Data[1] = txbuffer[0];	
//   FDCAN_TxFrame->Data[2] = txbuffer[1]>>8;	
//   FDCAN_TxFrame->Data[3] = txbuffer[1];
//   FDCAN_TxFrame->Data[4] = txbuffer[2]>>8;	
//   FDCAN_TxFrame->Data[5] = txbuffer[2];	
//   FDCAN_TxFrame->Data[6] = txbuffer[3]>>8;	
//   FDCAN_TxFrame->Data[7] = txbuffer[3];
//   USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);
//}


void DJI_Motor_CAN_TxMessage(DJI_Motor_Instance *DJI_Motor,int16_t *txbuffer)
{  
   FDCAN_TxFrame_TypeDef *FDCAN_TxFrame;
   if(DJI_Motor->FDCANFrame.hcan == &hfdcan1) FDCAN_TxFrame = &FDCAN1_TxFrame;
   if(DJI_Motor->FDCANFrame.hcan == &hfdcan2) FDCAN_TxFrame = &FDCAN2_TxFrame;
   if(DJI_Motor->FDCANFrame.hcan == &hfdcan3) FDCAN_TxFrame = &FDCAN3_TxFrame;
	
   FDCAN_TxFrame->Header.Identifier = DJI_Motor->FDCANFrame.TxIdentifier;
	
   FDCAN_TxFrame->Data[0] = txbuffer[0]>>8;	
   FDCAN_TxFrame->Data[1] = txbuffer[0];	
   FDCAN_TxFrame->Data[2] = txbuffer[1]>>8;	
   FDCAN_TxFrame->Data[3] = txbuffer[1];
   FDCAN_TxFrame->Data[4] = txbuffer[2]>>8;	
   FDCAN_TxFrame->Data[5] = txbuffer[2];	
   FDCAN_TxFrame->Data[6] = txbuffer[3]>>8;	
   FDCAN_TxFrame->Data[7] = txbuffer[3];
   USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);
}
/**
  * @brief  transform the Encoder(0-8192) to anglesum(3.4E38)
  * @param  *Info        pointer to a Motor_Data_Typedef structure that 
	*					             contains the infomation for the specified motor
  * @param  torque_ratio the specified motor torque ratio
  * @param  MAXEncoder   the specified motor max Encoder number
  * @retval anglesum
  */
static float DJI_Motor_Encoder_To_Anglesum(DJI_Motor_Data_Typedef *Data,float Torque_Ratio,uint16_t MAXEncoder)
{
  float res1 = 0,res2 =0;
  
  if(Data == NULL) return 0;
  
  /* Judge the motor Initlized */
  if(Data->Initlized != true)
  {
    /* update the last Encoder */
    Data->Last_MchanicalAngle = Data->MchanicalAngle;

    /* reset the angle */
    Data->Angle_DEG = 0;

    /* Set the init flag */
    Data->Initlized = true;
  }
  
  /* get the possiable min Encoder err */
  if(Data->MchanicalAngle < Data->Last_MchanicalAngle)
  {
      res1 = Data->MchanicalAngle - Data->Last_MchanicalAngle + MAXEncoder;
  }
  else if(Data->MchanicalAngle > Data->Last_MchanicalAngle)
  {
      res1 = Data->MchanicalAngle - Data->Last_MchanicalAngle - MAXEncoder;
  }
  res2 = Data->MchanicalAngle - Data->Last_MchanicalAngle;
  
  /* update the last Encoder */
  Data->Last_MchanicalAngle = Data->MchanicalAngle;
  
  /* transforms the Encoder data to tolangle */
	if(fabsf(res1) > fabsf(res2))
	{
		Data->Angle_DEG += (float)res2/(MAXEncoder*Torque_Ratio)*360.f;
	}
	else
	{
		Data->Angle_DEG += (float)res1/(MAXEncoder*Torque_Ratio)*360.f;
	}
  
  return Data->Angle_DEG;
}

/**
  * @brief  transform the Encoder(0-8192) to angle(-180-180)
  * @param  *Data        pointer to a Motor_Data_Typedef structure that 
	*					             contains the Data for the specified motor
  * @param  torque_ratio the specified motor torque ratio
  * @param  MAXEncoder   the specified motor max Encoder number
  * @retval angle
  */
float DJI_Motor_Encoder_To_Angle(DJI_Motor_Data_Typedef *Data,float torque_ratio,uint16_t MAXEncoder)
{	
  float Encoder_Err = 0.f;
  
  /* check the motor init */
  if(Data->Initlized != true)
  {
    /* update the last Encoder */
    Data->Last_MchanicalAngle = Data->MchanicalAngle;

    /* reset the angle */
    Data->Angle = Data->MchanicalAngle/(MAXEncoder*torque_ratio)*360.f;

    /* config the init flag */
    Data->Initlized = true;
  }
  
  Encoder_Err = Data->MchanicalAngle - Data->Last_MchanicalAngle;
  
  /* 0 -> MAXEncoder */		
  if(Encoder_Err > MAXEncoder*0.5f)
  {
    Data->Angle += (float)(Encoder_Err - MAXEncoder)/(MAXEncoder*torque_ratio)*360.f;
  }
  /* MAXEncoder-> 0 */		
  else if(Encoder_Err < -MAXEncoder*0.5f)
  {
    Data->Angle += (float)(Encoder_Err + MAXEncoder)/(MAXEncoder*torque_ratio)*360.f;
  }
  else
  {
    Data->Angle += (float)(Encoder_Err)/(MAXEncoder*torque_ratio)*360.f;
  }
  
  /* update the last Encoder */
  Data->Last_MchanicalAngle = Data->MchanicalAngle;
  
  /* loop constrain */
  Data->Angle = F_Loop_Constrain(Data->Angle,-180.f,180.f);

  return Data->Angle;
}


/**
  * @brief  Update the DJI motor Information
  * @param  Identifier  pointer to the specifies the standard identifier.
  * @param  Rx_Buf  pointer to the can receive data
  * @param  DJI_Motor pointer to a DJI_Motor_Info_t structure 
  *         that contains the information of DJI motor
  * @retval None
  */
static int DJI_addround_flag=0;
void DJI_Motor_Info_Update(uint32_t *Identifier, uint8_t *Rx_Buf,DJI_Motor_Instance *DJI_Motor)
{
	/* check the Identifier */
	if(*Identifier != DJI_Motor->FDCANFrame.RxIdentifier) return;
	
	/* transforms the  general motor data */
	DJI_Motor->Data.Last_MchanicalAngle = DJI_Motor->Data.MchanicalAngle;
	DJI_Motor->Data.Temperature = Rx_Buf[6];
	DJI_Motor->Data.MchanicalAngle  = ((int16_t)Rx_Buf[0] << 8 | (int16_t)Rx_Buf[1]);
	DJI_Motor->Data.Velocity = ((int16_t)Rx_Buf[2] << 8 | (int16_t)Rx_Buf[3]);
	DJI_Motor->Data.Current  = ((int16_t)Rx_Buf[4] << 8 | (int16_t)Rx_Buf[5]);
	int16_t diff =DJI_Motor->Data.MchanicalAngle -DJI_Motor->Data.Last_MchanicalAngle;
	if(diff !=DJI_Motor->Data.MchanicalAngle)
     DJI_addround_flag =1;
	if(DJI_addround_flag ==1)
	{
	  if(diff>4000)  DJI_Motor->Data.round--;
	  if(diff<-4000) DJI_Motor->Data.round++;	
	}
	DJI_Motor->Data.SpeedFilter =  (1.0f - SPEED_SMOOTH_COEF) * DJI_Motor->Data.SpeedFilter +
                           (float)(SPEED_SMOOTH_COEF * DJI_Motor->Data.Velocity);
    DJI_Motor->Data.CurrentFilter = (1.0f - CURRENT_SMOOTH_COEF) * DJI_Motor->Data.CurrentFilter +
                            CURRENT_SMOOTH_COEF * (float)(DJI_Motor->Data.Current);
	DJI_Motor->Data.Continuous_Mechanical_angle =DJI_Motor->Data.round *8192 + DJI_Motor->Data.MchanicalAngle; 
	DJI_Motor->Data.Angle     = DJI_Motor ->Data.MchanicalAngle * 0.0439453125f;
    DJI_Motor->Data.Angle_DEG = DJI_Motor ->Data.Continuous_Mechanical_angle * 0.0439453125f;
//	/* transform the Encoder to angle */
//	switch(DJI_Motor->Type)
//	{
//		case DJI_GM6020:

//		DJI_Motor->Data.Angle = DJI_Motor_Encoder_To_Angle(&DJI_Motor->Data,1.f,8192); //6020电机减速比为1:1 拥有绝对位置
//		DJI_Motor->Data.Angle_DEG = DJI_Motor->Data.Angle + DJI_Motor->Data.round *360;
//		break;
//	
//		case DJI_M3508:
//			DJI_Motor->Data.Angle = DJI_Motor_Encoder_To_Angle(&DJI_Motor->Data,3591.f/187.f,8192);
//			DJI_Motor->Data.Angle_DEG = DJI_Motor->Data.Angle + DJI_Motor->Data.round *360;
//		break;
//		
//		case DJI_M2006:
//			DJI_Motor->Data.Angle = DJI_Motor_Encoder_To_Angle(&DJI_Motor->Data,36.f,8192);
//		    DJI_Motor->Data.Angle_DEG = DJI_Motor->Data.Angle + DJI_Motor->Data.round *360;
//		break;
//		
//		default:break;
//	}
	Feed_Dog(DJI_Motor->watchdog);
}

