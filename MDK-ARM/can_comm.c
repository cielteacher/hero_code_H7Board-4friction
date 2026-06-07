#include "can_comm.h"
#include "stdlib.h"
#include "CRC.h"
#include "bsp_dwt.h"

/**
 * @brief 重置CAN comm的接收状态和buffer
 *
 * @param ins 需要重置的实例
 */
static void CANCommResetRx(CANCommInstance *ins)
{
	/* 当前已经收到的buffer清零 */
	memset(ins->raw_recvbuf, 0, ins->cur_recv_len);
	ins->recv_state = 0;    // 接收状态重置
	ins->cur_recv_len = 0;  // 当前已经收到的长度重置
}

/**
 * @brief cancomm的接收回调函数
 *
 * @param _instance
*/
 void CANCommRxCallback(uint32_t *Identifier,uint8_t *Rx_Buf,CANCommInstance *_instance)
{
   if(*Identifier != _instance->can_ins->RxIdentifier) return;
	for(int i=0;Rx_Buf[i]==NULL;i++)
	{
	   _instance->can_ins->rx_buff[i]=Rx_Buf[i];
	}
    /* 当前接收状态判断 */
    if (_instance->can_ins->rx_buff[0] == CAN_COMM_HEADER && _instance->recv_state == 0)  { // 之前尚未开始接收且此次包里第一个位置是帧头
        if (_instance->can_ins->rx_buff[1] == _instance->recv_data_len) { // 如果这一包里的datalen也等于我们设定接收长度(这是因为暂时不支持动态包长)
            _instance->recv_state = 1;  // 设置接收状态为1,说明已经开始接收
		}
        else
            return; // 直接跳过即可
    }
	
	if (_instance->recv_state)
	  { // 已经收到过帧头
		// 如果已经接收到的长度加上当前一包的长度大于总buf_len, 说明接收错误
		if (_instance->cur_recv_len + _instance->can_ins->rx_len > _instance->recv_buf_len) {
			CANCommResetRx(_instance);
			return;
	  }
		// 直接把当前接收到的数据接到buffer后面
		memcpy(_instance->raw_recvbuf + _instance->cur_recv_len, _instance->can_ins->rx_buff, _instance->can_ins->rx_len);
		_instance->cur_recv_len += _instance->can_ins->rx_len;
		
		// 收完这一包以后刚好等于buff_len, 说明已经收完了
		if (_instance->cur_recv_len == _instance->recv_buf_len)
		  {
			// 通过校验,复制数据到
			if (_instance->raw_recvbuf[_instance->recv_buf_len - 1] == CAN_COMM_TAIL)
			{
					memcpy(_instance->unpacked_recv_data, _instance->raw_recvbuf + 2, _instance->recv_data_len);
					_instance->recv_state = 0;
					_instance->cur_recv_len = 0;
					_instance->update_flag = 1;
					Feed_Dog(_instance->Dog);
			}
			CANCommResetRx(_instance);
			return; // 重置状态然后返回
	     }
	}
}

static void CANCommLostCallback(void *cancomm)
{
    CANCommInstance *comm = (CANCommInstance *)cancomm;
    CANCommResetRx(comm);
}

CANCommInstance *CANCommInit(CANComm_Init_Config_s comm_config)
{
	CANCommInstance *ins = (CANCommInstance *)malloc(sizeof(CANCommInstance) );
	memset(ins, 0, sizeof(CANCommInstance));
	
	/* 给数组分配内存 */
	ins->recv_data_len = comm_config.recv_data_len;
	ins->recv_buf_len  = comm_config.recv_data_len + CAN_COMM_OFFSET_BYTES;
	ins->raw_recvbuf   = (uint8_t * )RMLIB_MALLOC(comm_config.recv_data_len + CAN_COMM_OFFSET_BYTES);
    
    ins->send_data_len = comm_config.send_data_len;
	ins->raw_sendbuf   = (uint8_t * )RMLIB_MALLOC(comm_config.send_data_len + CAN_COMM_OFFSET_BYTES);
	ins->send_buf_len  = comm_config.send_data_len + CAN_COMM_OFFSET_BYTES;
	ins->unpacked_recv_data = (uint8_t * )RMLIB_MALLOC(comm_config.recv_data_len);
	
	ins->raw_sendbuf[0] = CAN_COMM_HEADER; // 发送头部直接设置避免每次发送都要重新赋值
	ins->raw_sendbuf[1] = comm_config.send_data_len; // datalen
	ins->raw_sendbuf[comm_config.send_data_len + CAN_COMM_OFFSET_BYTES - 1] = CAN_COMM_TAIL; // 尾部
	
	ins->can_ins->Tx.hcan = comm_config.can_config.hcan;
	ins->can_ins->RxIdentifier = comm_config.can_config.RxIdentifier;
	ins->can_ins->Tx.Header.Identifier =comm_config.can_config.TxIdentifier;
	
	// watch_dog
	comm_config.dog_config.watch_callback = CANCommLostCallback;
	comm_config.dog_config.owner_id = (void *)ins;
	
	ins->Dog = WatchDog_Init(comm_config.dog_config);
	return ins ;
}
RM_Status CANSetDLC(CANInstance *_instance, uint8_t length)
{
    // 发送长度错误!检查调用参数是否出错,或出现野指针/越界访问
    if (length > 8 || length == 0){ // 安全检查
         _instance->Tx.Header.DataLength = 8;
         return RM_ERROR;
	} else 
	    _instance->Tx.Header.DataLength = length;
	return RM_SUCCESS;
}
void CANCommSend(FDCAN_HandleTypeDef *hcan,uint32_t Identifier, uint8_t *Data)
{
	FDCAN_TxFrame_TypeDef *FDCAN_TxFrame;
	FDCAN_TxFrame->hcan = hcan;
	if(FDCAN_TxFrame->hcan == &hfdcan1) FDCAN_TxFrame = &FDCAN1_TxFrame;
	if(FDCAN_TxFrame->hcan == &hfdcan2) FDCAN_TxFrame = &FDCAN2_TxFrame;
	if(FDCAN_TxFrame->hcan == &hfdcan3) FDCAN_TxFrame = &FDCAN3_TxFrame;
	
	FDCAN_TxFrame->Header.Identifier = Identifier;
	FDCAN_TxFrame->Data[0] = Data[0];	
    FDCAN_TxFrame->Data[1] = Data[1];	
    FDCAN_TxFrame->Data[2] = Data[2];	
    FDCAN_TxFrame->Data[3] = Data[3];
	FDCAN_TxFrame->Data[4] = Data[4];	
    FDCAN_TxFrame->Data[5] = Data[5];	
    FDCAN_TxFrame->Data[6] = Data[6];	
    FDCAN_TxFrame->Data[7] = Data[7];
    HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame->hcan,&FDCAN_TxFrame->Header,FDCAN_TxFrame->Data);
}
//void CANCommSend(CANCommInstance *instance, uint8_t *txbuffer)
//{
//	uint8_t *buffer;
//    FDCAN_TxFrame_TypeDef *FDCAN_TxFrame;
//	if(instance->can_ins->Tx.hcan == &hfdcan1) FDCAN_TxFrame = &FDCAN1_TxFrame;
//	if(instance->can_ins->Tx.hcan == &hfdcan2) FDCAN_TxFrame = &FDCAN2_TxFrame;
//	if(instance->can_ins->Tx.hcan == &hfdcan3) FDCAN_TxFrame = &FDCAN3_TxFrame;

//    FDCAN_TxFrame->Header.Identifier = instance->can_ins->Tx.Header.Identifier;
//	for(int i=0;i<instance->send_data_len;i+=8)
//	{
//	  buffer[0] = 0xA5;
//	  buffer[1] = instance->send_buf_len;
//	  buffer[i+2] = txbuffer[i];
//	  buffer[instance->send_buf_len - 1] = 0x5A;
//	}
//    for(int i=0;i<instance->send_buf_len;i+=8)
//	{	
//	    FDCAN_TxFrame->Data[i+0] = buffer[0];	
//		FDCAN_TxFrame->Data[i+1] = buffer[1];	
//		FDCAN_TxFrame->Data[i+2] = buffer[2];	
//		FDCAN_TxFrame->Data[i+3] = buffer[3];
//		FDCAN_TxFrame->Data[i+4] = buffer[4];	
//		FDCAN_TxFrame->Data[i+5] = buffer[5];	
//		FDCAN_TxFrame->Data[i+6] = buffer[6];	
//		FDCAN_TxFrame->Data[i+7] = buffer[7];
//		USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);
//	}
//}

///**
// * @brief 单片机通信发送函数 （已弃用crc8）
//*/
//HAL_StatusTypeDef CANCommSend(CANCommInstance *instance, uint8_t *data)
//{
//	static uint8_t crc8, send_len;
//	HAL_StatusTypeDef state;
//	uint8_t tx_buff[8];
//    
//    // 将data copy到raw_sendbuf中,计算crc8
//    memcpy(instance->raw_sendbuf + 2, data, instance->send_data_len);
////    crc8 = Verify_CRC8_Check_Sum(instance->raw_sendbuf + 2, instance->send_data_len);
////    instance->raw_sendbuf[2 + instance->send_data_len] = crc8;

//    // CAN单次发送最大为8字节,如果超过8字节,需要分包发送
//    for (size_t i = 0; i < instance->send_buf_len; i += 8)
//    { // 如果是最后一包,send len将会小于8,要修改CAN的txconf中的DLC位,调用bsp_can提供的接口即可
//        send_len = instance->send_buf_len - i >= 8 ? 8 : instance->send_buf_len - i;
//        CANSetDLC(instance->can_ins, send_len);
//        memcpy(tx_buff, instance->raw_sendbuf + i, send_len);
//        state = HAL_FDCAN_AddMessageToTxFifoQ(instance->can_ins->Tx.hcan,&instance->can_ins->Tx.Header,data);
//		
//    }
//	return state;
//}

void *CANCommGet(CANCommInstance *instance)
{
	instance->update_flag = 0;  // 读取后将更新flag为0
	
	return instance->unpacked_recv_data;
}

