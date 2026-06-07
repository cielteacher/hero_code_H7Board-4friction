#ifndef _CAN_COMM_H
#define _CAN_COMM_H

#include "bsp_can.h"
#include "WatchDog.h"
#include "bsp_supervise.h"
#include "motor.h"
#define MX_CAN_COMM_COUNT 4 // 注意均衡负载,一条总线上不要挂载过多的外设

#define CAN_COMM_MAX_BUFFSIZE 60 // 最大发送/接收字节数,如果不够可以增加此数值
#define CAN_COMM_HEADER 's'      // 帧头
#define CAN_COMM_TAIL 'e'        // 帧尾
//#define CAN_COMM_OFFSET_BYTES 4  // 's'+ datalen + 'e' + crc16
#define CAN_COMM_OFFSET_BYTES 3  // 's'+ datalen + 'e'

#pragma pack(1)
typedef struct _CANInstance
{
    FDCAN_TxFrame_TypeDef Tx;
	uint32_t RxIdentifier;   /*!< Specifies FDCAN recieved identifier */
    uint32_t tx_id;                // 发送id
    uint8_t rx_buff[8];            // 接收缓存,最大消息长度为8
    uint32_t rx_id;                // 接收id
    uint8_t rx_len;                // 接收长度,可能为0-8
    // 接收的回调函数,用于解析接收到的数据
    void (*can_module_callback)(struct _CANInstance *); // callback needs an instance to tell among registered ones
    void *id;                                // 使用can外设的模块指针(即id指向的模块拥有此can实例,是父子关系)
} CANInstance;
#pragma pack()

#pragma pack(1)
/* CAN comm 结构体, 拥有CAN comm的app应该包含一个CAN comm指针 */
typedef struct
{
	CANInstance *can_ins;
	/* 发布部分 */
	uint8_t send_data_len; // 发送数据长度
	uint8_t send_buf_len;  // 发送缓冲区长度,为发送数据长度+帧头单包数据长度帧尾以及校验和
//	uint8_t raw_sendbuf[CAN_COMM_MAX_BUFFSIZE + CAN_COMM_OFFSET_BYTES];// 额外4个bytes保存帧头帧尾和校验和
	uint8_t *raw_sendbuf;// 额外4个bytes保存帧头帧尾和校验和
    /* 接收部分 */
	uint8_t recv_data_len; // 接收数据长度
	uint8_t recv_buf_len;  // 接收缓冲区长度,为接收数据长度+帧头单包数据长度帧尾以及校验和
//	uint8_t raw_recvbuf[CAN_COMM_MAX_BUFFSIZE + CAN_COMM_OFFSET_BYTES]; // 额外4个bytes保存帧头帧尾和校验和
//	uint8_t unpacked_recv_data[CAN_COMM_MAX_BUFFSIZE];
	uint8_t *raw_recvbuf; // 额外4个bytes保存帧头帧尾和校验和
	uint8_t *unpacked_recv_data; // 接收缓冲区
	/* 接收和更新标志位 */
	uint8_t recv_state;     // 接收状态
	uint8_t cur_recv_len; // 当前已经接收到的数据长度(包括帧头帧尾datalen和校验和)
    uint8_t update_flag;  // 数据更新标志位,当接收到新数据时,会将此标志位置1,调用CANCommGet()后会将此标志位置0
    WatchDog_TypeDef *Dog;
	FPS_t fps;
} CANCommInstance;

/* CAN comm 初始化结构体 */
typedef struct
{
    Motor_CANFrameInfo_typedef can_config; // CAN初始化结构体
    uint8_t send_data_len;        // 发送数据长度
    uint8_t recv_data_len;        // 接收数据长度  
	WatchDog_Init_config dog_config; // 看门狗
} CANComm_Init_Config_s;

#pragma pack()

/**
 * @brief 初始化CANComm
 *
 * @param config CANComm初始化结构体
 *
**/
CANCommInstance *CANCommInit(CANComm_Init_Config_s comm_config);

/**
 * @brief 通过CANComm发送数据
 *
 * @param instance cancomm实例
 * @param data 注意此地址的有效数据长度需要和初始化时传入的datalen相同
 */
//HAL_StatusTypeDef CANCommSend(CANCommInstance *instance, uint8_t *data);

/**
 * @brief 获取CANComm接收的数据,需要自己使用强制类型转换将返回的void指针转换成指定类型
 *
 * @attention 注意如果希望直接通过转换指针访问数据,如果数据是union或struct,要检查是否使用了pack(n)
 *            CANComm接收到的数据可以看作是pack(1)之后的,是连续存放的.
 *            如果使用了pack(n)可能会导致数据错乱,并且无法使用强制类型转换通过memcpy直接访问,转而需要手动解包.
 *            强烈建议通过CANComm传输的数据使用pack(1)
 */
void *CANCommGet(CANCommInstance *instance);
void CANCommSend(FDCAN_HandleTypeDef *hcan,uint32_t Identifier, uint8_t *Data);
void CANCommRxCallback(uint32_t *Identifier,uint8_t *Rx_Buf,CANCommInstance *_instance);

#endif 

