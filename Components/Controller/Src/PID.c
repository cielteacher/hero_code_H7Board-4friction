/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : PID.c
  * @brief          : PID functions 
  * @author         : GrassFan Wang
  * @date           : 2024/12/29
  * @version        : v1.1
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "PID.h"
#include "bsp_dwt.h"
/* Includes ------------------------------------------------------------------*/

/**
 * @brief 初始化PID参数.
 * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @Param Param: 指向PID参数的浮点数指针，包含PID参数信息.
 * @retval PID错误状态.
 */
static PID_Status_e PID_Param_Init(PID_Info_TypeDef *PID,float Param[PID_PARAMETER_NUM])
{
    //判断PID类型和参数是否为空 若为空 返回PID_FAILED_INIT（初始化失败）
    if(PID->Type == PID_Type_None || Param == NULL)
    {
      return PID_FAILED_INIT;
    }
    
    //初始化PID参数
    PID->Param.KP = Param[0];
    PID->Param.KI = Param[1];
    PID->Param.KD = Param[2];
    PID->Param.Alpha = Param[3];
    if( PID->Param.Alpha > 0.f &&  PID->Param.Alpha < 1.f) 
		LowPassFilter1p_Init(&PID->Dout_LPF,PID->Param.Alpha);
		
		PID->Param.Deadband = Param[4];
    PID->Param.LimitIntegral = Param[5];
    PID->Param.LimitOutput = Param[6];

    //清除PID错误计数
    PID->ERRORHandler.ErrorCount = 0;

		//返回PID_ERROR_NONE（无错误状态）
    return PID_ERROR_NONE;
}
//------------------------------------------------------------------------------


/**
 * @brief 清除PID计算值，将所有输出赋0.
 * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @retval 无.
 */
static void PID_Calc_Clear(PID_Info_TypeDef *PID)
{
	//将所有输出赋0
	memset(PID->Err,0,sizeof(PID->Err));
	PID->Integral = 0;
		
	PID->Pout = 0;
	PID->Iout = 0;
	PID->Dout = 0;
	PID->Output = 0;
}
//------------------------------------------------------------------------------


/**
 * @brief 初始化PID控制器.
 * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @Param Type: PID控制器类型.
 * @Param Param:指向PID参数的浮点数指针，包含PID参数信息.
 * @retval PID错误状态.
 */
void PID_Init(PID_Info_TypeDef *PID,PID_Type_e Type,float Param[PID_PARAMETER_NUM])
{
	
		PID->Type = Type;

		PID->PID_Calc_Clear = PID_Calc_Clear;
        PID->PID_Param_Init = PID_Param_Init;

		PID->PID_Calc_Clear(PID);
    PID->ERRORHandler.Status = PID->PID_Param_Init(PID, Param);
}
//------------------------------------------------------------------------------


/**
  * @brief 判断PID错误状态
  * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
  * @retval 无.
  */
static void PID_ErrorHandle(PID_Info_TypeDef *PID)
{
		/* Judge NAN/INF */
		if(isnan(PID->Output) == true || isinf(PID->Output)==true)
		{
				PID->ERRORHandler.Status = PID_CALC_NANINF;
		}
}
//------------------------------------------------------------------------------

/**
  * @brief  PID控制器计算函数
  * @Param  *PID pointer to a PID_TypeDef_t structure that contains
  *              the configuration information for the specified PID. 
  * @Param  Target  Target for the PID controller
  * @Param  Measure Measure for the PID controller
  * @retval the PID Output
  */
float PID_Calculate(PID_Info_TypeDef *PID, float Target,float Measure)
{		
  /* update the PID error status */
  PID_ErrorHandle(PID);
  if(PID->ERRORHandler.Status != PID_ERROR_NONE)
  {
    PID->PID_Calc_Clear(PID);
    return 0;
  }
  
  /* update the target/measure */
  PID->Target =  Target;
  PID->Measure = Measure;

  /* update the error */
	PID->Err[2] = PID->Err[1];
	PID->Err[1] = PID->Err[0];
	PID->Err[0] = PID->Target - PID->Measure;
		
  if(fabsf(PID->Err[0]) >= PID->Param.Deadband)
  {
		/* update the PID controller output */
		if(PID->Type == PID_POSITION)
		{
      /* Update the PID Integral */
      if(PID->Param.KI != 0)
        PID->Integral += PID->Err[0];
      else
        PID->Integral = 0;

      VAL_LIMIT(PID->Integral,-PID->Param.LimitIntegral,PID->Param.LimitIntegral);
      
      /* Update the Proportional Output,Integral Output,Derivative Output */
      PID->Pout = PID->Param.KP * PID->Err[0];
      PID->Iout = PID->Param.KI * PID->Integral;
      PID->Dout = PID->Param.KD * (PID->Err[0] - PID->Err[1]);
      if( PID->Param.Alpha > 0.f &&  PID->Param.Alpha < 1.f){
			
				 PID->Dout_LPF.Alpha = PID->Param.Alpha;
			   PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);
			
			}
      /* update the PID output */
      PID->Output = PID->Pout + PID->Iout + PID->Dout;
      VAL_LIMIT(PID->Output,-PID->Param.LimitOutput,PID->Param.LimitOutput);
		}
		else if(PID->Type == PID_VELOCITY)
		{
      /* Update the Proportional Output,Integral Output,Derivative Output */
      PID->Pout = PID->Param.KP * (PID->Err[0] - PID->Err[1]);
      PID->Iout = PID->Param.KI * (PID->Err[0]);
      PID->Dout = PID->Param.KD * (PID->Err[0] - 2.f*PID->Err[1] + PID->Err[2]);
      if( PID->Param.Alpha > 0.f &&  PID->Param.Alpha < 1.f){
			
				 PID->Dout_LPF.Alpha = PID->Param.Alpha;
			   PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);
			
			}
      /* update the PID output */
      PID->Output += PID->Pout + PID->Iout + PID->Dout;
      VAL_LIMIT(PID->Output,-PID->Param.LimitOutput,PID->Param.LimitOutput);
		}
  }

  return PID->Output;
}
//------------------------------------------------------------------------------

/**
 * @file    PID.c
 * @author  yao
 * @date    1-May-2020
 * @brief   PID模块
 **/

//#include "PID.h"


float PID_Control(float current, float expected, PID *parameter) {
	parameter->ref = expected;
	parameter->measure = current;
	
    parameter->dt = DWT_GetDeltaT((void *)&parameter->DWT_CNT); // 获取两次pid计算的时间间隔,用于积分和微分
    parameter->error_now = expected - current;

    if(fabs(parameter->error_now) < parameter->DeadBand) {
        parameter->error_now = 0.0f;                   
        parameter->error_last = parameter->error_now;
	    parameter->last_measure = parameter->measure; 
        parameter->ITerm = 0;
//		parameter->Iout *= 0.8f;
		return parameter->pid_out;
	}

	// 抗饱和积分  (P->PreError+P->LastError)/2*(P->PreError - P->I_L)/(P->I_U - P->I_L);
	if (fabs(parameter->error_now) < fabs(parameter->inter_threLow))
	{
	// 梯形积分 
		if(parameter->error_now <= 0)
			parameter->ITerm = (parameter->error_now + parameter->error_last + parameter->DeadBand) / 2;
		else
			parameter->ITerm = (parameter->error_now + parameter->error_last - parameter->DeadBand) / 2;
	}
	else if(fabs(parameter->error_now) < fabs(parameter->inter_threUp))
	{
		if(parameter->error_now <= 0)
			parameter->ITerm = (parameter->error_now + parameter->error_last + parameter->DeadBand) / 2 * (parameter->error_now - parameter->inter_threLow)/(parameter->inter_threUp - parameter->inter_threLow);
		else
			parameter->ITerm = (parameter->error_now + parameter->error_last - parameter->DeadBand) / 2 * (parameter->error_now - parameter->inter_threLow)/(parameter->inter_threUp - parameter->inter_threLow);
	}
	else
		 parameter->ITerm = 0;
	// 比例计算
	parameter->Pout = parameter->Kp * parameter->error_now;
	//  微分计算 微分先行
	parameter->Dout = parameter->Kd * (parameter->last_measure - parameter->measure);
	// 积分限幅
	parameter->Iout += parameter->ITerm * parameter->Ki * parameter->dt;
	limit(parameter->Iout, parameter->interlimit, -parameter->interlimit);
	// 输出计算
	parameter->pid_out = parameter->Pout + parameter->Iout + parameter->Dout;
	limit(parameter->pid_out, parameter->outlimit, -parameter->outlimit);
	parameter->error_last = parameter->error_now;
	
	parameter->last_measure = parameter->measure; 
	return parameter->pid_out;
}

float PID_Control_Smis(float current, float expected, PID_Smis *parameter, float speed) {
    parameter->dt = DWT_GetDeltaT((void *)&parameter->DWT_CNT); // 获取两次pid计算的时间间隔,用于积分和微分

    parameter->error_now = expected - current;

    if(fabs(parameter->error_now) < parameter->DeadBand){
        parameter->error_last = parameter->error_now;
		parameter->error_now = 0.0f;
//        parameter->Iout = 0;
        parameter->ITerm = 0;
		return parameter->pid_out;
	}
	
	// 抗饱和积分  (P->PreError+P->LastError)/2*(P->PreError - P->I_L)/(P->I_U - P->I_L);
	if (fabs(parameter->error_now) < fabs(parameter->inter_threLow))
	{
	// 梯形积分 
		if(parameter->error_now <= 0)
			parameter->ITerm = (parameter->error_now + parameter->error_last + parameter->DeadBand) / 2;
		else
			parameter->ITerm = (parameter->error_now + parameter->error_last - parameter->DeadBand) / 2;
	}
	else if(fabs(parameter->error_now) < fabs(parameter->inter_threUp))
	{
		if(parameter->error_now <= 0)
			parameter->ITerm = (parameter->error_now + parameter->error_last + parameter->DeadBand) / 2 * (parameter->error_now - parameter->inter_threLow)/(parameter->inter_threUp - parameter->inter_threLow) ;
		else
			parameter->ITerm = (parameter->error_now + parameter->error_last - parameter->DeadBand) / 2 * (parameter->error_now - parameter->inter_threLow)/(parameter->inter_threUp - parameter->inter_threLow);
	}
	else 
		 parameter->ITerm = 0;
		
	// 比例计算
	parameter->Pout = parameter->Kp * parameter->error_now;
	//  微分先行
	parameter->Dout = parameter->Kd * speed;
	// 积分限幅
	parameter->Iout += parameter->ITerm * parameter->Ki * parameter->dt;
	limit(parameter->Iout, parameter->interlimit, -parameter->interlimit);
	// 输出计算
	parameter->pid_out = parameter->Pout + parameter->Iout + parameter->Dout;
	// 输出滤波
////		parameter->pid_out = parameter->last_pid_out * ( 1 - parameter->Output_LPF_RC ) + parameter->pid_out;
	// 输出限幅
	limit(parameter->pid_out, parameter->outlimit, -parameter->outlimit);
	parameter->error_last = parameter->error_now;
	parameter->last_pid_out = parameter->pid_out;
	return parameter->pid_out;
}

float PID_Increment(float current, float expect, PID_ADD *parameter) {
    parameter->error_now = expect - current;

    parameter->increament =
            parameter->Kp * (parameter->error_now - parameter->error_next) + parameter->Ki * (parameter->error_now) + 
            parameter->Kd * (parameter->error_now - 2 * parameter->error_next + parameter->error_last);
    
    parameter->error_last = parameter->error_next;
    parameter->error_next = parameter->error_now;
    
    return parameter->increament;
}

float FeedForward_Calc(FeedForward_Typedef *FF, float In) {
	FF->dt = DWT_GetDeltaT((void *)&FF->DWT_CNT);
    FF->Now_DeltIn = In;
    
    FF->Ref_dot  = (FF->Now_DeltIn - FF->Last_DeltIn) / FF->dt;
	FF->Ref_ddot = (FF->Ref_dot - FF->Last_dout) / FF->dt;
	
	FF->Out = FF->Now_DeltIn * FF->K1 + FF->Ref_dot * FF->K2 + FF->Ref_ddot * FF->K3;
	
	FF->Last_DeltIn = FF->Now_DeltIn;
    FF->Last_dout = FF->Ref_dot;
    limit(FF->Out,FF->OutMax,-FF->OutMax);

    return FF->Out;
}

void PID_IoutReset(PID *parameter)
{
	parameter->Iout = 0;
	parameter->pid_out = 0;
}