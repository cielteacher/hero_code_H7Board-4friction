/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Remote_Control.c
  * @brief          : remote_control interfaces functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "stdlib.h"
#include "string.h"
#include "math.h"
#include "watchdog.h"
#include <stdio.h>
#include <string.h>
/* Exported defines -----------------------------------------------------------*/

/**@brief 去除遥控器摇杆死区 */
#define deadline_limit(value, dealine)                     \
	{                                                      \
		if ((value) <= (dealine) && (value) >= -(dealine)) \
			value = 0;                                     \
	}
	
	
/**
 * @brief Length of SBUS received data
 */
#define SBUS_RX_BUF_NUM		21u
/**
 * @brief offset of remote control channel data
 */
#define RC_CH_VALUE_OFFSET		1024U

/**
 * @brief judgement keyboard set short time
 */
#define KEY_SET_SHORT_TIME		50U
/**
 * @brief judgement keyboard set long time
 */
#define KEY_SET_LONG_TIME		1000U

/**
 * @brief status of keyboard up
 */
#define KEY_UP                    0x00U
/**
 * @brief status of keyboard down
 */
#define KEY_DOWN                  0x01U

/**
 * @brief MAX speed of mouse speed
 */
#define MOUSE_SPEED_MAX		300U

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef enum that contains the status of the keyboard.
 */
//#define RC_FRAME_LENGTH 18u
#define REMOTE_CONTROLLER_STICK_OFFSET 1024

/**@brief 去除遥控器摇杆死区 */
#define deadline_limit(value, dealine)                     \
	{                                                      \
		if ((value) <= (dealine) && (value) >= -(dealine)) \
			value = 0;                                     \
	}
	
// 获取按键操作
#define KEY_PRESS 0
#define KEY_STATE 1
#define KEY_PRESS_WITH_CTRL 1
#define KEY_PRESS_WITH_SHIFT 2

typedef enum {
    REMOTE_INPUT = 2,        //!<@brief 遥控器输入
    KEY_MOUSE_INPUT = 1,     //!<@brief 键盘输入
    STOP = 0,                //!<@brief 急停模式
} InputMode_e;
typedef	struct
	{
		int16_t ch[4];
		uint8_t mode_sw;
        uint8_t pause;
        uint8_t fn_1;
        uint8_t fn_2;
        uint16_t wheel;
        uint8_t trigger;
	} rc_t;
typedef	struct
	{
		int16_t x;
		int16_t y;
		int16_t z;
		uint8_t last_press_l;
		uint8_t last_press_r;
		uint8_t last_press_m;
		uint8_t press_l;
		uint8_t press_r;
		uint8_t press_m;
	} mouse_t;
	
typedef union
{   
    struct // 用于访问键盘状态
    {
		uint16_t W: 1;
		uint16_t S: 1;
		uint16_t A: 1;
		uint16_t D: 1;
		uint16_t Shift: 1;
		uint16_t Ctrl: 1;
		uint16_t Q: 1;
		uint16_t E: 1;
		uint16_t R: 1;
		uint16_t F: 1;
		uint16_t G: 1;
		uint16_t Z: 1;
		uint16_t X: 1;
		uint16_t C: 1;
		uint16_t V: 1;
		uint16_t B: 1;
    };
    uint16_t keys; // 用于memcpy而不需要进行强制类型转换
} Key_t;

#define Key_W 0
#define Key_S 1
#define Key_D 2
#define Key_A 3
#define Key_Shift 4
#define Key_Ctrl 5
#define Key_Q 6
#define Key_E 7
#define Key_R 8
#define Key_F 9
#define Key_G 10
#define Key_Z 11
#define Key_X 12
#define Key_C 13
#define Key_V 14
#define Key_B 15

/**
 * @brief typedef structure that contains the information for the remote control.
 */
typedef  struct
{    
	float Key_CH[4];    //!<@brief 遥控器CH遥感数据
	float Mouse_Ch[3];  // !<@brief 鼠标数据
	rc_t rc;  /*遥控器数据*/
    mouse_t mouse;  /*鼠标数据*/
    Key_t key[3];
    Key_t Lastkey[3];
	uint8_t key_count[3][16];
    InputMode_e RemoteMode;
	bool rc_lost;   /*!< lost flag */
	uint8_t online_cnt;   /*!< online count */
	WatchDog_TypeDef *remote_dog;
	uint16_t crc16; 
} Remote_Info_Typedef;

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief remote control structure variable
 */
extern Remote_Info_Typedef remote_ctrl;
/**
 * @brief remote control usart RxDMA MultiBuffer
 */
extern uint8_t SBUS_MultiRx_Buf[2][SBUS_RX_BUF_NUM];

extern void Remote_Init();

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief  convert the remote control received message
  */
extern void SBUS_TO_RC(volatile const uint8_t *sbus_buf, Remote_Info_Typedef *remote_ctrl);
/**
  * @brief  clear the remote control data while the device offline
  */
extern void Remote_Message_Moniter(Remote_Info_Typedef *remote_ctrl);

/**
  * @brief  report the cover status that acrroding the key_R swicthing
  */
extern Remote_Info_Typedef remote_ctrl;

#endif //REMOTE_CONTROL_H


