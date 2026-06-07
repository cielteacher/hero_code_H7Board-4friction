/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Referee_System_Info.c
  * @brief          : Referee_System_Info interfaces functions 
  * @author         : GrassFan Wang
  * @date           : 2025/1/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Referee_System.h"
#include "CRC.h"
#include "string.h"

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief Referee_System_Info_RxDMA MultiBuffer
 */
uint8_t Referee_System_Info_MultiRx_Buf[2][REFEREE_RXFRAME_LENGTH];

/**
 * @brief Referee structure variable
 */
Referee_System_Info_TypeDef Referee_System_Info;
/* Private function prototypes -----------------------------------------------*/
static uint32_t bit8TObit32(uint8_t change_info[4]);
static uint32_t bit8TObit64(uint8_t change_info[8]);
static float    bit8TOfloat32(uint8_t change_info[4]);
static uint8_t bit32TObit8(uint8_t Index_need,uint32_t bit32);
static int16_t bit8TObit16(uint8_t change_info[2]);
static uint8_t bit16TObit8(uint8_t Index_need,int16_t bit16);

/**
 * @brief  transform the bit8 to bit32
*/
static uint32_t bit8TObit32(uint8_t change_info[4])
{
	union
	{
    uint32_t bit32;
		uint8_t  byte[4];
	}u32val;

  u32val.byte[0] = change_info[0];
  u32val.byte[1] = change_info[1];
  u32val.byte[2] = change_info[2];
  u32val.byte[3] = change_info[3];

	return u32val.bit32;
}
//------------------------------------------------------------------------------
static uint32_t bit8TObit64(uint8_t change_info[8]){
 	union
	{
    uint64_t bit32;
		uint8_t  byte[4];
	}u64val;

  u64val.byte[0] = change_info[0];
  u64val.byte[1] = change_info[1];
  u64val.byte[2] = change_info[2];
  u64val.byte[3] = change_info[3];

	return u64val.bit32;

}
/**
 * @brief  transform the bit8 to float32
*/
static float bit8TOfloat32(uint8_t change_info[4])
{
	union
	{
    float float32;
		uint8_t  byte[4];
	}u32val;

  u32val.byte[0] = change_info[0];
  u32val.byte[1] = change_info[1];
  u32val.byte[2] = change_info[2];
  u32val.byte[3] = change_info[3];

	return u32val.float32;
}
//------------------------------------------------------------------------------

/**
 * @brief  transform the bit32 to bit8
*/
static uint8_t bit32TObit8(uint8_t Index_need,uint32_t bit32)
{
	union
	{
    uint32_t  bit32;
		uint8_t  byte[4];
	}u32val;

  u32val.bit32 = bit32;

	return u32val.byte[Index_need];
}
//------------------------------------------------------------------------------

/**
 * @brief  transform the bit8 to bit16
*/
static int16_t bit8TObit16(uint8_t change_info[2])
{
	union
	{
    int16_t  bit16;
		uint8_t  byte[2];
	}u16val;

  u16val.byte[0] = change_info[0];
  u16val.byte[1] = change_info[1];

	return u16val.bit16;
}
//------------------------------------------------------------------------------

/**
 * @brief  transform the bit16 to bit8
*/
static uint8_t bit16TObit8(uint8_t Index_need,int16_t bit16)
{
	union
	{
    int16_t  bit16;
		uint8_t  byte[2];
	}u16val;

  u16val.bit16 = bit16;
	return u16val.byte[Index_need];
}
//------------------------------------------------------------------------------
float PitchSlope; 

void Referee_System_Info_Update(uint32_t *Identifier, uint8_t *Rx_Buf,Referee_System_Info_TypeDef *Referee_System_Info)
{
   if(*Identifier == 0x101)
   {
     Referee_System_Info->robot_status.shooter_barrel_heat_limit = (uint16_t)Rx_Buf[0];
	 Referee_System_Info->power_heat_data.shooter_42mm_barrel_heat =(uint16_t)(Rx_Buf[1]<<8 | Rx_Buf[2]);
	 Referee_System_Info->game_status.game_progress= (uint8_t)(Rx_Buf[3] >> 4);
	 Referee_System_Info->robot_status.robot_id  = (uint8_t)(Rx_Buf[3] & 0x0F);
	 Referee_System_Info->shoot_data.initial_speed = (uint16_t)(Rx_Buf[4]<<8 | Rx_Buf[5])*0.01; 
   }
}


