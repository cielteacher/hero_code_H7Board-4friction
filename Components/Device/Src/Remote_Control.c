


/* Includes ------------------------------------------------------------------*/
#include "Remote_Control.h"
#include "ramp.h"
#include "PID.h"
#include "Task_init.h"
extern int u8Remote_flag;
void Task_Remote(void *pvParameters);
/* Exported variables ---------------------------------------------------------*/
/**
 * @brief remote control structure variable
 */
 TaskHandle_t Task_Remote_Handle;
  Remote_Info_Typedef remote_ctrl={
	.online_cnt = 0xFAU,
	.rc_lost = true,
};
  

void RCLostCallback(void * id)
{
	memset(&remote_ctrl.key, 0, sizeof(remote_ctrl.key) );
	memset(&remote_ctrl.key_count, 0, sizeof(remote_ctrl.key_count) );
}
/**@brief 遥控器数据乱码检测 */
uint8_t REMOTE_IfDataError( void *id)
{
	if ( (remote_ctrl.rc.mode_sw != 0 && remote_ctrl.rc.mode_sw != 1 && remote_ctrl.rc.mode_sw != 2)
	|| (remote_ctrl.rc.pause != 0 && remote_ctrl.rc.pause != 1)
	|| (remote_ctrl.rc.fn_1 != 0  && remote_ctrl.rc.fn_1 != 1)
	|| (remote_ctrl.rc.fn_2 != 0  && remote_ctrl.rc.fn_2 != 1)
	|| (remote_ctrl.rc.trigger != 0  && remote_ctrl.rc.trigger != 1)
	|| (remote_ctrl.rc.ch[1] > 1684 || remote_ctrl.rc.ch[0] < 364)
	|| (remote_ctrl.rc.ch[2] > 1684 || remote_ctrl.rc.ch[1] < 364)
	|| (remote_ctrl.rc.ch[3] > 1684 || remote_ctrl.rc.ch[2] < 364)
	|| (remote_ctrl.rc.wheel > 1684 || remote_ctrl.rc.wheel < 364))
		return 0;
	else
		return 1;
}

void Remote_Init() {
	WatchDog_Init_config RC_Dog = {
		.watch_callback = RCLostCallback,
		.feed_callback = REMOTE_IfDataError,
		.dog_name = "RemoteDog",
		.owner_id = &remote_ctrl,
		.Max_num = 8,
	};
   remote_ctrl.RemoteMode = STOP;
   remote_ctrl.remote_dog = WatchDog_Init(RC_Dog);
 	xTaskCreate((TaskFunction_t)Task_Remote,             "Task_Remote",             128*2 , NULL, 7, &Task_Remote_Handle);
}

/**
 * @brief remote control usart RxDMA MultiBuffer
 */
__attribute__((section (".AXI_SRAM"))) uint8_t SBUS_MultiRx_Buf[2][SBUS_RX_BUF_NUM];
 
/* Private variables ---------------------------------------------------------*/
/**
 * @brief structure that contains the information of keyboard
 */


__weak void STOPControlProcess(void) 
{
	memset(&remote_ctrl.key, 0, sizeof(remote_ctrl.key) );
	memset(&remote_ctrl.key_count, 0, sizeof(remote_ctrl.key_count) );
    return;
}
/**
  * @brief  convert the remote control received message
  * @param  sbus_buf: pointer to a array that contains the information of the received message.
  * @param  remote_ctrl: pointer to a Remote_Info_Typedef structure that
  *         contains the information  for the remote control.
  * @retval none
  */

void RemoteControlProcess(void)
{
	remote_ctrl.RemoteMode = REMOTE_INPUT;
	
	remote_ctrl.Key_CH[0]  = (float )(remote_ctrl.rc.ch[0] - REMOTE_CONTROLLER_STICK_OFFSET)/ 660;
	remote_ctrl.Key_CH[1]  = (float )(remote_ctrl.rc.ch[1] - REMOTE_CONTROLLER_STICK_OFFSET)/ 660;
	remote_ctrl.Key_CH[2]  = (float )(remote_ctrl.rc.ch[2] - REMOTE_CONTROLLER_STICK_OFFSET)/ 660;
	remote_ctrl.Key_CH[3]  = (float )(remote_ctrl.rc.ch[3] - REMOTE_CONTROLLER_STICK_OFFSET)/ 660;
	
	deadline_limit(remote_ctrl.Key_CH[0] , 0.01f);
	deadline_limit(remote_ctrl.Key_CH[1] , 0.01f);
	deadline_limit(remote_ctrl.Key_CH[2] , 0.01f);
	deadline_limit(remote_ctrl.Key_CH[3] , 0.01f);
}

/**
 * @brief 键鼠模式控制回调函数
 */
void MouseKeyControlProcess(void) 
{
	remote_ctrl.RemoteMode=KEY_MOUSE_INPUT;
	
	limit (remote_ctrl.mouse. x,660,-660);
	limit (remote_ctrl.mouse. y,660,-660);
	limit (remote_ctrl.mouse. z,660,-660);
	
	remote_ctrl.Mouse_Ch[0]=(float)(remote_ctrl.mouse. x)/660;
	remote_ctrl.Mouse_Ch[1]=(float)(remote_ctrl.mouse. y)/660;
	remote_ctrl.Mouse_Ch[2]=(float)(remote_ctrl.mouse. z)/660;

	deadline_limit(remote_ctrl.Mouse_Ch[0],0.01f);
	deadline_limit(remote_ctrl.Mouse_Ch[1],0.01f);
	deadline_limit(remote_ctrl.Mouse_Ch[2],0.01f);
}
void SBUS_TO_RC(volatile const uint8_t *sbus_buf, Remote_Info_Typedef  *remote_ctrl)
{
    if (sbus_buf == NULL || remote_ctrl == NULL) return;
    if(sbus_buf[0]!= 0xA9 || sbus_buf[1]!= 0x53)  return;
    /* Channel 0, 1, 2, 3 */
	remote_ctrl->rc.ch[0] = (sbus_buf[2] | (sbus_buf[3] << 8)) & 0x07FF ;
    remote_ctrl->rc.ch[1] = ((sbus_buf[3] >> 3) | (sbus_buf[4] << 5)) & 0x07FF ;
    remote_ctrl->rc.ch[2] = ((sbus_buf[4] >> 6) | (sbus_buf[5] << 2) | (sbus_buf[6] << 10)) & 0x07FF ;
    remote_ctrl->rc.ch[3] = ((sbus_buf[6] >> 1) | (sbus_buf[7] << 7)) & 0x07FF ;

    remote_ctrl->rc.mode_sw = (sbus_buf[7] >> 4 & 0x0003);
    remote_ctrl->rc.pause   = (sbus_buf[7] >> 6 & 0x0001);
    remote_ctrl->rc.fn_1    = (sbus_buf[7] >> 7 & 0x0001);
	remote_ctrl->rc.fn_2    = (sbus_buf[8]      & 0x0001);
	remote_ctrl->rc.wheel   =((sbus_buf[8] >> 1) | (sbus_buf[9]<<7))& 0x07FF;
	remote_ctrl->rc.trigger = (sbus_buf[9] >> 4 & 0x0001);   

    /* Mouse axis: X, Y, Z */
    remote_ctrl->mouse.x = (int16_t)(sbus_buf[10] | (sbus_buf[11] << 8));
    remote_ctrl->mouse.y = (int16_t)(sbus_buf[12] | (sbus_buf[13] << 8));
    remote_ctrl->mouse.z = (int16_t)(sbus_buf[14] | (sbus_buf[15] << 8));

    /* Mouse Left, Right Is Press  */
    remote_ctrl->mouse.press_l = sbus_buf[16]    & 0x0003;
    remote_ctrl->mouse.press_r = sbus_buf[16]>>2 & 0x0003;
    remote_ctrl->mouse.press_m = sbus_buf[16]>>4 & 0x0003;

    /* KeyBoard value */
    *(uint16_t * ) & (remote_ctrl->key[KEY_PRESS]) = (uint16_t)(sbus_buf[17] | sbus_buf[18] << 8 );
    remote_ctrl->crc16   =  (sbus_buf[19]  | (sbus_buf[20]<<8)) &  0x07FF;
//    remote_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
//    remote_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
//    remote_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
//    remote_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
//    remote_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;
    
		/* reset the online count */
		remote_ctrl->online_cnt = 0xFAU;	
		/* reset the lost flag */
		remote_ctrl->rc_lost = false;
		
    if (remote_ctrl->key[KEY_PRESS].Ctrl) // ctrl键按下
        remote_ctrl->key[KEY_PRESS_WITH_CTRL] = remote_ctrl->key[KEY_PRESS];
    else
        memset(&remote_ctrl->key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (remote_ctrl->key[KEY_PRESS].Shift) // shift键按下
        remote_ctrl->key[KEY_PRESS_WITH_SHIFT] = remote_ctrl->key[KEY_PRESS];
    else
        memset(&remote_ctrl->key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));
	
    uint16_t key_now = remote_ctrl->key[KEY_PRESS].keys,                     // 当前按键是否按下
        key_last = remote_ctrl->Lastkey[KEY_PRESS].keys,                     // 上一次按键是否按下
        key_with_ctrl = remote_ctrl->key[KEY_PRESS_WITH_CTRL].keys,          // 当前ctrl组合键是否按下
        key_with_shift = remote_ctrl->key[KEY_PRESS_WITH_SHIFT].keys,        //  当前shift组合键是否按下
        key_last_with_ctrl = remote_ctrl->Lastkey[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = remote_ctrl->Lastkey[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下
	
	    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            remote_ctrl->key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            remote_ctrl->key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            remote_ctrl->key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }
	  memcpy(&remote_ctrl->Lastkey, &remote_ctrl->key, sizeof(remote_ctrl->key));
	
	    switch (remote_ctrl->rc.mode_sw) {
        case REMOTE_INPUT:
            //遥控器控制模式
            RemoteControlProcess();
            break;

        case KEY_MOUSE_INPUT:
            //键鼠控制模式
		    MouseKeyControlProcess();
            break;
        case STOP:
			remote_ctrl->RemoteMode = STOP;
            STOPControlProcess();
            break;
    }
    remote_ctrl->mouse.last_press_l = remote_ctrl->mouse.press_l;
    remote_ctrl->mouse.last_press_r = remote_ctrl->mouse.press_r;
	Feed_Dog(remote_ctrl->remote_dog);
}
//------------------------------------------------------------------------------

/**
  * @brief  clear the remote control data while the device offline
  * @param  remote_ctrl: pointer to a Remote_Info_Typedef structure that
  *         contains the information  for the remote control.
  * @retval none
  */
void Remote_Message_Moniter(Remote_Info_Typedef  *remote_ctrl)
{
  /* Juege the device status */
  if(remote_ctrl->online_cnt <= 0x32U)
  {
    /* clear the data */
    memset(remote_ctrl,0,sizeof(Remote_Info_Typedef));

    /* reset the online count */
		
    /* set the lost flag */
		remote_ctrl->rc_lost = true;
		
  }
  else if(remote_ctrl->online_cnt > 0)
  {
    /* online count decrements which reseted in received interrupt  */
    remote_ctrl->online_cnt--;
  }
}

void Task_Remote(void *pvParameters)
{
    static portTickType CurrentTime;
    static RM_Status tmp_status;
    for(;;)
    {
        CurrentTime = xTaskGetTickCount();
       
            if(u8Remote_flag == 0)
            {
               SBUS_TO_RC(SBUS_MultiRx_Buf[0],&remote_ctrl);					
            }
            else if(u8Remote_flag == 1)
            {
               SBUS_TO_RC(SBUS_MultiRx_Buf[1],&remote_ctrl);					
            }
        vTaskDelayUntil(&CurrentTime, 10);
    }
}

//void Remote_Message_Moniter(void *id)
//{
//  /* Juege the device status */
//  if(remote_ctrl.online_cnt <= 0x32U)
//  {
//    /* clear the data */
//    memset(&remote_ctrl,0,sizeof(Remote_Info_Typedef));

//    /* reset the online count */
//		
//    /* set the lost flag */
//		remote_ctrl.rc_lost = true;
//		
//  }
//  else if(remote_ctrl.online_cnt > 0)
//  {
//    /* online count decrements which reseted in received interrupt  */
//    remote_ctrl.online_cnt--;
//  }
//}
//------------------------------------------------------------------------------


