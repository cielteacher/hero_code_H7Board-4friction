/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Motor.c
  * @brief          : Motor interfaces functions 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Motor.h"
#include "math.h"
int fsgn(float x) {
    return (x != 0.0f ? (x < 0.0f ? -1 : 1) : 0);
}

float sgn_like(float x, float d) {
    if (fabs(x) >= d)
        return fsgn(x);
    else
        return x / d;
}

int16_t QuickCentering(int32_t Mch, uint16_t Exp) {
    int16_t Exp_ = (Exp + 4095) % 8192;
    if (Exp_ < Exp)
        return Mch < Exp_ ? Exp - 8192 : Exp;
    else
        return Mch > Exp_ ? Exp + 8192 : Exp;
//     int16_t Mch_ = Mch % 8192;
//	if(abs(Exp - Mch) >= 4096)
//	  return Exp + 8192;
//	else 
//	  return Exp;
	
}

float QuickCentering_DEG(float Ang, uint16_t Exp, int8_t round) {
    float Exp_ = (Exp + 4095) % 8192;
    if (Exp_ < Exp)
        return Ang < Exp_ * 0.0439453125f + round * 360.0f ? Exp * 0.0439453125f - 180.0f + round * 360.0f : Exp * 0.0439453125f + round * 360.0f;
    else
        return Ang > Exp_ * 0.0439453125f + round * 360.0f ? Exp * 0.0439453125f + 180.0f + round * 360.0f : Exp * 0.0439453125f + round * 360.0f;
}

float RAMP_float( float final, float now, float ramp )
{
    float	buffer =final - now;
    if (buffer > 0)
    {
        if (buffer > ramp)  
                now += ramp;  
        else
                now += buffer;
    }
    else
    {
        if (buffer < -ramp)
                now += -ramp;
        else
                now += buffer;
    }
    return now;
}
//------------------------------------------------------------------------------

void SMC_SetConfig(Smc_config* config, float kp, float kd, float kmax, ReachingLaw reaching_law, float outputMax)
{
    config->kp = kp;
    config->kd = kd;
    config->kmax = kmax;
    config->reaching_law = reaching_law;
    config->outputMax = outputMax;
}

void SMC_Init(Smc* smc, Smc_config* config)
{
    smc->config = *config;
}
 
void SMC_Calc(Smc* smc, float ref, float fdb) {
	smc->ref = ref;
    smc->fdb = fdb;
	smc->error[1] = smc->error[0];
	smc->error[0] = smc->ref - smc->fdb;
	
	float u;
	u = smc->config.reaching_law(smc->error[0]);
	
    smc->output = smc->config.kp * smc->error[0]                        // 经典滑膜面选择
	               + smc->config.kd * (smc->error[0] - smc->error[1])   // kd
	               + smc->config.kmax * u;
 	if( smc->output < -smc->config.outputMax ) smc->output =  -smc->config.outputMax;
	if( smc->output > +smc->config.outputMax ) smc->output =  +smc->config.outputMax;
		
}

// 最简单的趋近律
// 易产生震动
float ReachingLaw_sgn(float error) { return fsgn(error); }

// 根号趋近
// 根号趋近
// 能有效减小稳态误差
float ReachingLaw_sqrt(float error) {
    float u;
    if (error > 0) {
        arm_sqrt_f32(fabs(error), &u);
    } else if (error < 0) {
        arm_sqrt_f32(fabs(error), &u);
        u *= -1;
    } else
        u = 0;

    return u;
}
/**
 * @brief The structure that contains the Information of joint motor.Use DM 8009 motor.
// */
//DM_Motor_Info_Typedef DM_8009_Motor[4]= {
//    
//	  [0] = {
//			.Control_Mode = MIT,
//			.Param_Range ={
//			   .P_MAX = 3.141593f,
//			   .V_MAX = 45.f,
//			   .T_MAX = 54.f		
//			},
//		  .FDCANFrame = {
//				 .TxIdentifier = 0x01,
//				 .RxIdentifier = 0x11,
//			},
//		},
//		
//    [1] = {
//			.Control_Mode = MIT,	
//			.Param_Range ={
//			   .P_MAX = 3.141593f,
//			   .V_MAX = 45.f,
//			   .T_MAX = 54.f		
//				
//			},	
//		  .FDCANFrame = {
//				 .TxIdentifier = 0x02,
//				 .RxIdentifier = 0x12,
//			},
//		},
//		
//    [2] = {
//			.Control_Mode = MIT,
//      .Param_Range ={
//			   .P_MAX = 3.141593f,
//			   .V_MAX = 45.f,
//			   .T_MAX = 54.f		
//				
//			},	
//		  .FDCANFrame = {
//				 .TxIdentifier = 0x03,
//				 .RxIdentifier = 0x13,
//			},
//		},
//		
//	  [3] = {
//			 .Control_Mode = MIT,	
//			 .Param_Range ={
//			   .P_MAX = 3.141593f,
//			   .V_MAX = 45.f,
//			   .T_MAX = 54.f		
//				
//			},	
//		  .FDCANFrame = {
//				 .TxIdentifier = 0x04,
//				 .RxIdentifier = 0x14,
//			},
//		},
//  

//};
//------------------------------------------------------------------------------

/**
//  * @brief  编码器值转化为角度(累加 最到到float最大值)
//  */
//static float DJI_Motor_Encoder_To_Anglesum(DJI_Motor_Data_Typedef *,float ,uint16_t );
///**
//  * @brief  编码器值转化为角度(范围 正负180度)
//  */
//static float DJI_Motor_Encoder_To_Angle(DJI_Motor_Data_Typedef *,float ,uint16_t );

//float F_Loop_Constrain(float Input, float Min_Value, float Max_Value);

//static float uint_to_float(int X_int, float X_min, float X_max, int Bits);

//static int float_to_uint(float x, float x_min, float x_max, int bits);

//------------------------------------------------------------------------------


//------------------------------------------------------------------------------



