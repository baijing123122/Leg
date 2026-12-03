#include "bsp_can.h"
#include "FreeRTOS.h"
#include "task.h"

/*******************************************************************************************************
CAN滤波器配置以及CAN初始化：H723 使用 FDCAN
********************************************************************************************************/
uint8_t FDCAN_Init(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo)
{
    FDCAN_FilterTypeDef fdcan_filter = {0};

    fdcan_filter.IdType = FDCAN_STANDARD_ID;  // 过滤标准ID
    fdcan_filter.FilterIndex = 0;             
    fdcan_filter.FilterType = FDCAN_FILTER_MASK; //使用掩码格式来判断过滤器
    fdcan_filter.FilterConfig = (fifo == FDCAN_RX_FIFO0) ? FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_TO_RXFIFO1; //在初始化里决定什么数据要进哪个FIFO
    
    fdcan_filter.FilterID1 = 0x00; //滤波器
    fdcan_filter.FilterID2 = 0x00;

		//开启接收通知
		if (fifo == FDCAN_RX_FIFO0)
		{
			if (HAL_FDCAN_ActivateNotification(
            hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
        return HAL_ERROR;
		}
		else
	  {
			if (HAL_FDCAN_ActivateNotification(
            hfdcan, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0) != HAL_OK)
        return HAL_ERROR;
		}
			
    // 配置过滤器；如果配置操作失败，返回错误
    if (HAL_FDCAN_ConfigFilter(hfdcan, &fdcan_filter) != HAL_OK)
        return HAL_ERROR;

    //接收的数据如果未通过上面的过滤器（四种帧，标准，扩展，远程标准，远程扩展） ,就直接拒绝
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
        return HAL_ERROR;
				
    //如果启动外设失败
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
        return HAL_ERROR;

    return HAL_OK;
}

/*******************************************************************************************************
发送前的仲裁
********************************************************************************************************/
volatile uint32_t Can1_TxFailCount = 0;
volatile uint32_t Can2_TxFailCount = 0;
volatile uint32_t Can3_TxFailCount = 0;
/* 当前用于任务上下文，不在中断中调用。 */
HAL_StatusTypeDef FDCAN_TrySend(FDCAN_HandleTypeDef *hfdcan,
																const FDCAN_TxHeaderTypeDef *header,
																const uint8_t *data)
{
    HAL_StatusTypeDef result;

		//确保在进行这个函数的时候，没有别的任务会向这个FD_CAN递交数据
    taskENTER_CRITICAL();

		//将报文交给FDCAN外设
		//HAL_OK，提交成功
		//非HAL_OK，提交失败，说明此时这个FDCAN外设在处理别的信息
    result = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, header, data);

			//如果是Can1的数据
    if (hfdcan->Instance == FDCAN1 && result != HAL_OK)
    {
        Can1_TxFailCount++; //用来判断CAN是否一直发送失败
    }
		//如果是Can2的数据
    if (hfdcan->Instance == FDCAN2 && result != HAL_OK)
    {
        Can2_TxFailCount++; //用来判断CAN是否一直发送失败
    }
		//如果是Can3的数据
    if (hfdcan->Instance == FDCAN3 && result != HAL_OK)
    {
        Can3_TxFailCount++; //用来判断CAN是否一直发送失败
    }

    taskEXIT_CRITICAL();

    return result;
}


/*******************************************************************************************************
CAN发送
********************************************************************************************************/
uint8_t FDCAN_CLASSIC_TxMessage(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t len, uint8_t *data)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};

    if (hfdcan == NULL || data == NULL || len > 8 || id > 0x7FF)
        return 1;

    tx_header.Identifier = id;                    // 报文ID
    tx_header.IdType = FDCAN_STANDARD_ID;         // 标准ID
    tx_header.TxFrameType = FDCAN_DATA_FRAME;     // 数据帧
    tx_header.DataLength = len;                   // 当前HAL中，0~8直接对应长度
    
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;       // 经典CAN格式
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;      // 关闭速率切换
    if (FDCAN_TrySend(hfdcan, &tx_header, data) != HAL_OK)
        return 1;

    return 0;
}


/*******************************************************************************************************
CAN FD发送：标准ID，开启BRS，使用发送FIFO
返回：0 入队成功；1 入队失败
********************************************************************************************************/
uint8_t FDCAN_BRS_TxMessage(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t len, uint8_t *data)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};

    if (hfdcan == NULL || data == NULL || len > 8 || id > 0x7FF)
        return 1;

    tx_header.Identifier = id;                   // 报文ID
    tx_header.IdType = FDCAN_STANDARD_ID;        // 标准ID
    tx_header.TxFrameType = FDCAN_DATA_FRAME;    // 数据帧
    tx_header.DataLength = len;                  // 当前HAL中，0~8直接对应长度
    
    tx_header.FDFormat = FDCAN_FD_CAN;           // CAN FD格式
    tx_header.BitRateSwitch = FDCAN_BRS_ON;      // 开启数据阶段速率切换

    if (FDCAN_TrySend(hfdcan, &tx_header, data) != HAL_OK)
        return 1;

    return 0;
}
