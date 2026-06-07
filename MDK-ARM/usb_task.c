/**
  ****************************(C) COPYRIGHT 2024 Polarbear*************************
  * @file       usb_task.c/h
  * @brief      通过USB串口与上位机通信
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Jun-24-2024     Penguin         1. done

  @verbatim
  =================================================================================

  =================================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear*************************
*/

#include "usb_task.h"

#include <stdbool.h>
#include <string.h>

#include "CRC.h"
#include "cmsis_os.h"
#include "usb_debug.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_conf.h"
#include "WatchDog.h"
#include "bsp_dwt.h"
#include "INS_Task.h"
#include "Referee_System.h"
#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t usb_high_water;
#endif

#define PI 3.14159265358979f
#define USB_TASK_CONTROL_TIME 1  // ms USB任务执行频率

#define USB_OFFLINE_THRESHOLD 100  // ms USB离线时间阈值
#define USB_CONNECT_CNT 10

// clang-format off
// 发送时间间隔，每次发送经过以下时间后发送消息
#define SEND_DURATION_Imu         1   // ms
#define SEND_DURATION_Cap         100  // ms
#define SEND_DURATION_Debug       5   // ms
#define SEND_DURATION_RobotInfo   10  // ms
#define SEND_DURATION_Pid         10  // ms
#define SEND_DURATION_AllRobotHp  10  // ms
#define SEND_DURATION_GameStatus  10  // ms
#define SEND_DURATION_RobotMotion 10  // ms
// clang-format on

#define USB_RX_DATA_SIZE 512  // byte
#define USB_RECEIVE_LEN 50   // byte
#define HEADER_SIZE 3         // byte
extern Gimbal_ctrl_cmd_t gimbal_control;
extern Referee_System_Info_TypeDef Referee_System_Info;
// ##send_name 是一个预处理器操作符，用于将 send_name 的值与 字符 连接
// 检查是否已经过了一定的时间间隔， 超过时间间隔后，发送消息
#define CheckDurationAndSend(send_name)                                                  \
    do {                                                                                 \
        if ((HAL_GetTick() - LAST_SEND_TIME.##send_name) >= SEND_DURATION_##send_name) { \
            LAST_SEND_TIME.##send_name = HAL_GetTick();                                  \
            UsbSend##send_name##Data();                                                  \
        }                                                                                \
    } while (0)

// Variable Declarations
static uint8_t USB_RX_BUF[USB_RX_DATA_SIZE];

// 记录通信时间戳
static  float USB_DWT_CNT = 0, IMU_DWT_CNT = 0;          

static const Imu_t * IMU;
static const ChassisSpeedVector_t * FDB_SPEED_VECTOR;
 //视觉接收全局变量
//extern Aim_Rx_t Aim_Rx;
WatchDog_TypeDef *UsbDog;
ReceiveVisionData_t ReceiveVisionData;
ReceiveQuantaData_t	ReceiveQuantaData;
	
// 判断USB连接状态用到的一些变量
bool USB_OFFLINE = true;
static uint32_t RECEIVE_TIME = 0;
static uint32_t LATEST_RX_TIMESTAMP = 0;
static uint32_t CONTINUE_RECEIVE_CNT = 0;

// 数据发送结构体
// clang-format off
static SendDataImu_s         SEND_DATA_IMU;             // 发送IMU数据
static SendCapabilitiesData_s Send_Capabilities_Data;   
// clang-format on
	
// 数据接收结构体
// static ReceiveDataVirtualRc_s RECEIVE_VIRTUAL_RC_DATA;  // 机器人虚拟遥控器结构体

// 机器人控制指令数据
//static RobotCmdData_t ROBOT_CMD_DATA;
// static RC_ctrl_t VIRTUAL_RC_CTRL;

// 发送数据间隔时间
typedef struct
{
    uint32_t Imu;
	uint32_t Cap;
} LastSendTime_t;
static LastSendTime_t LAST_SEND_TIME;

uint8_t a = 10;
/*******************************************************************************/
/* Main Function                                                               */
/*******************************************************************************/

static void UsbSendData(void);
static void UsbSendCapabilitiesData(void);
static void UsbReceiveData(void);
static void UsbInit(void);

/*******************************************************************************/
/* Send Function                                                               */
/*******************************************************************************/

static void UsbSendImuData(void);
static void UsbSendDebugData(void);
static void UsbSendRobotInfoData(void);
static void UsbSendAllRobotHpData(void);
static void UsbSendGameStatusData(void);
static void UsbSendRobotMotionData(void);
static void UsbOfflineCaback(void *id);   //!< @brief  虚拟串口离线回调函数

/*******************************************************************************/
/* Receine Function                                                               */
/*******************************************************************************/
void VisionDataReceive(uint8_t *data,uint8_t id);
/******************************************************************/
/* Task                                                           */
/******************************************************************/

float send_tims, send_tim, last_tim;
float last_receive_tim;
/**
 * @brief      USB任务主函数
 * @param[in]  argument: 任务参数
 * @retval     None
 */
void Task_Usb(void *pvParameters)
{
    vTaskDelay(10);  //等待USB设备初始化完成
    UsbInit();
    static uint8_t cnt;
    while (1) {
//		if(cnt++ >= 2) {
//            cnt = 0;
			last_tim = DWT_GetTimeline_ms() - send_tim;
			send_tim = DWT_GetTimeline_ms();//DWT_GetDeltaT((void *)&USB_DWT_CNT) * 1000.0f;
			UsbSendData();
			send_tims = DWT_GetTimeline_ms() - send_tim;
//		}
		
        UsbReceiveData();
//        if (HAL_GetTick() - RECEIVE_TIME > USB_OFFLINE_THRESHOLD) {
//            USB_OFFLINE = true;
//            CONTINUE_RECEIVE_CNT = 0;
//        } else if (CONTINUE_RECEIVE_CNT > USB_CONNECT_CNT) {
//            USB_OFFLINE = false;
//        } else {
//            CONTINUE_RECEIVE_CNT++;
//        }
        
        vTaskDelay(USB_TASK_CONTROL_TIME);

//#if INCLUDE_uxTaskGetStackHighWaterMark
//        usb_high_water = uxTaskGetStackHighWaterMark(NULL);
//#endif
    }
}

/*******************************************************************************/
/* Main Function                                                               */
/*******************************************************************************/

/**
 * @brief      USB初始化
 * @param      None
 * @retval     None
 */
static void UsbInit(void)
{
    // 订阅数据
    // IMU = Subscribe(IMU_NAME);                        // 获取IMU数据指针
    // FDB_SPEED_VECTOR = Subscribe(CHASSIS_FDB_SPEED_NAME);  // 获取底盘速度矢量指针

    // 数据置零
    memset(&LAST_SEND_TIME, 0, sizeof(LastSendTime_t));

    // 1.初始化IMU数据包
    SEND_DATA_IMU.frame_header.sof = SEND_SOF;
    SEND_DATA_IMU.frame_header.len = (uint8_t)(sizeof(SendDataImu_s));
    SEND_DATA_IMU.frame_header.id  = SEND_IMU_DATA_ID;
	SEND_DATA_IMU.eof = SEND_EOF;
	Send_Capabilities_Data.frame_header.sof = SEND_SOF;
	Send_Capabilities_Data.frame_header.len = (uint8_t)(sizeof(SendCapabilitiesData_s));
	Send_Capabilities_Data.frame_header.id = SEND_Capabilities_DATA_ID;
	Send_Capabilities_Data.eof = SEND_EOF;
//    Append_CRC8_Check_Sum(  // 添加帧头 CRC8 校验位
//        (uint8_t *)(&SEND_DATA_IMU.frame_header), sizeof(SEND_DATA_IMU.frame_header));

	/* 初始化虚拟串口看门狗 */
	WatchDog_Init_config UsbConfig = {
		.watch_callback = UsbOfflineCaback,
		.dog_name = "USBDOG",
		.owner_id = 0,
		.Max_num = 10,
	};
	UsbDog = WatchDog_Init(UsbConfig);

}

/**
 * @brief      用USB发送数据
 * @param      None
 * @retval     None
 */
static void UsbSendData(void)
{
    // 发送Imu数据
//    CheckDurationAndSend(Imu);
	if ((HAL_GetTick() - LAST_SEND_TIME.Imu) >= SEND_DURATION_Imu) { 
		LAST_SEND_TIME.Imu = HAL_GetTick();                                  
		SEND_DATA_IMU.time_stamp = HAL_GetTick();
		UsbSendImuData();		
	}
    if ((HAL_GetTick() - LAST_SEND_TIME.Cap) >= SEND_DURATION_Cap) { 
		LAST_SEND_TIME.Cap = HAL_GetTick();                                  
		Send_Capabilities_Data.time_stamp = HAL_GetTick();
		UsbSendCapabilitiesData();		
	}	
}

/**
 * @brief      USB接收数据
 * @param      None
 * @retval     None
 */ 
static void UsbReceiveData(void)
{
    static uint32_t len = USB_RECEIVE_LEN;
    static uint8_t * rx_data_start_address = USB_RX_BUF;  // 接收数据包时存放于缓存区的起始位置
    static uint8_t * rx_data_end_address;  // 接收数据包时存放于缓存区的结束位置
    uint8_t * sof_address = USB_RX_BUF;

    // 计算数据包的结束位置
    rx_data_end_address = rx_data_start_address + USB_RECEIVE_LEN;
    // 读取数据
    USB_Receive(rx_data_start_address, &len);  // Read data into the buffer

    while (sof_address <= rx_data_end_address) {  // 解析缓冲区中的所有数据包
        // 寻找帧头位置
        while (*(sof_address) != RECEIVE_SOF && (sof_address <= rx_data_end_address)) {
            sof_address++;
        }
        // 判断是否超出接收数据范围
        if (sof_address > rx_data_end_address) {
            break;  // 退出循环
        }       
            uint8_t data_len = sof_address[1];
            uint8_t data_id = sof_address[2];         
      
         VisionDataReceive(sof_address,data_id);

          sof_address += (data_len + HEADER_SIZE + 1);
    }
    // 更新下一次接收数据的起始位置
    if (sof_address > rx_data_start_address + USB_RECEIVE_LEN) {
        // 缓冲区中没有剩余数据，下次接收数据的起始位置为缓冲区的起始位置
        rx_data_start_address = USB_RX_BUF;
    } else {
        uint16_t remaining_data_len = USB_RECEIVE_LEN - (sof_address - rx_data_start_address);
        // 缓冲区中有剩余数据，下次接收数据的起始位置为缓冲区中剩余数据的起始位置
        rx_data_start_address = USB_RX_BUF + remaining_data_len;
        // 将剩余数据移到缓冲区的起始位置
        memcpy(USB_RX_BUF, sof_address, remaining_data_len);
    }
//		if((HAL_GetTick()- last_receive_tim) >= 100){
//		  last_receive_tim = HAL_GetTick();
//			memset(USB_RX_BUF,0,sizeof(USB_RX_BUF));
//			memset(&ReceiveVisionData,0,sizeof(ReceiveVisionData_t));
//		}
}

/*******************************************************************************/
/* Send Function                                                               */
/*******************************************************************************/

/**
 * @brief 发送IMU数据
 * @param duration 发送周期
 */
static void UsbSendImuData(void)
{
    if (INS_Info.ins_dog->state != Dog_Online) {
        return;
    }
       if(Referee_System_Info.shoot_data.initial_speed == 0)			
			SEND_DATA_IMU.data.bullet_speed = 11.65;
		else
			SEND_DATA_IMU.data.bullet_speed = Referee_System_Info.shoot_data.initial_speed;
			SEND_DATA_IMU.data.yaw = INS_Info.Yaw_Angle * PI /180.0f;
			SEND_DATA_IMU.data.pitch = -INS_Info.Pitch_Angle * PI /180.0f;
			SEND_DATA_IMU.data.roll = INS_Info.Roll_Angle * PI /180.0f;

			SEND_DATA_IMU.data.yaw_vel = INS_Info.Yaw_Gyro;
			SEND_DATA_IMU.data.pitch_vel = -INS_Info.Pitch_Gyro;
			SEND_DATA_IMU.data.roll_vel = INS_Info.Roll_Gyro;
	        SEND_DATA_IMU.data.self_color = Referee_System_Info.robot_status.robot_id ;//red: 0 biue: 1
	USB_Transmit((uint8_t *)&SEND_DATA_IMU, sizeof(SendDataImu_s));
}
static void UsbSendCapabilitiesData(void)
{
    if(gimbal_control.mode == GIMBAL_AIM_MODE)
		Send_Capabilities_Data.data.following = 1;
	else
		Send_Capabilities_Data.data.following = 0;
	Send_Capabilities_Data.data.power_rune = 0;
	Send_Capabilities_Data.data.quanta = 1;
	USB_Transmit((uint8_t *)&Send_Capabilities_Data, sizeof(SendCapabilitiesData_s));
}
/*******************************************************************************/
/* Receive Function                                                            */
/*******************************************************************************/
/* 自瞄数据接收 */			   
void VisionDataReceive(uint8_t *data,uint8_t id)
{
	if(id == 0x02)
      memcpy(&ReceiveVisionData, data, sizeof(ReceiveVisionData_t)); 
    if(id == 0x04)	
	  memcpy(&ReceiveQuantaData, data, sizeof(ReceiveQuantaData_t)); 
	// 接收状态更新
    Feed_Dog(UsbDog);
}

// 虚拟串口数据丢失处理
void UsbOfflineCaback(void *id)
{
}
