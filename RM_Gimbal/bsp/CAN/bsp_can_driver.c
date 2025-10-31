/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_can_driver.c
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/



/************************************头文件*******************************************/
#include "bsp_can_driver.h"



/************************************宏定义*******************************************/




/***********************************数据声明******************************************/



/***********************************函数声明******************************************/



/***********************************全局变量******************************************/



/***********************************函数定义******************************************/





/*******************************用户数据定义************************************/

/***********************************对外接口赋值************************************/

/*******************************************************************************/

static void bsp_can_driver_Filter_Init(CAN_HandleTypeDef* hcanx,
                                       CAN_FilterTypeDef* CAN_Filter) {
    CAN_Filter->FilterFIFOAssignment = CAN_RX_FIFO0; // 筛选器被关联到FIFO0
    CAN_Filter->FilterBank           = 0;            // 筛选器组0
    CAN_Filter->SlaveStartFilterBank = 0;
    CAN_Filter->FilterMode  = CAN_FILTERMODE_IDMASK; // 工作在ID掩码模式
    CAN_Filter->FilterScale = CAN_FILTERSCALE_32BIT; // 筛选器位宽为单个32位。
    CAN_Filter->FilterActivation = ENABLE;           // 使能筛选器
    /* 使能筛选器，按照标志的内容进行比对筛选，扩展ID不是如下的就抛弃掉，是的话，会存入FIFO0。
     */
    CAN_Filter->FilterIdHigh     = 0x0000; // 要筛选的ID高位
    CAN_Filter->FilterIdLow      = 0x0000; // 要筛选的ID低位
    CAN_Filter->FilterMaskIdHigh = 0x0000; // 筛选器高16位每位不须匹配
    CAN_Filter->FilterMaskIdLow  = 0x0000; // 筛选器低16位每位不须匹配
    HAL_CAN_ConfigFilter(hcanx, CAN_Filter);
}

void bsp_can_driver_RXInit(CAN_HandleTypeDef* hcanx) {
    static CAN_FilterTypeDef CAN_Filter = {0};
    /*使能滤波器*/
    bsp_can_driver_Filter_Init(hcanx, &CAN_Filter);
    /*启用CAN*/
    HAL_CAN_Start(hcanx);
    /*使能CAN的IT中断*/
    HAL_CAN_ActivateNotification(hcanx,
                                 CAN_IT_RX_FIFO0_MSG_PENDING); //  CAN_IT_FMP0
}

void bsp_can_driver_read(void* p_container, CAN_HandleTypeDef* hcanx) {
    bsp_can_driver_t* p_canDriver     = p_container;
    Can_rx_Data_t Can_rx_Data         = {0};
    CAN_RxHeaderTypeDef CANx_RxHeader = {0};
    HAL_CAN_GetRxMessage(hcanx, CAN_RX_FIFO0, &CANx_RxHeader,
                         Can_rx_Data.RxBuffer);
    Can_rx_Data.Canx         = hcanx;
    Can_rx_Data.CAN_RxHeader = CANx_RxHeader; // ID

    p_canDriver->interuption_interface.pf_intcallback(&Can_rx_Data);
    __HAL_CAN_CLEAR_FLAG(hcanx, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void bsp_can_driver_write(CAN_HandleTypeDef* hcanx, uint32_t id_type,
                          uint32_t id, uint8_t* data, uint32_t size) {
    uint32_t mailbox                 = 0;
    CAN_TxHeaderTypeDef CAN_TxHeader = {0};

    if (id_type == CAN_ID_STD) {
        CAN_TxHeader.StdId = id;
    }
    else {
        CAN_TxHeader.ExtId = id; // ID号
    }

    CAN_TxHeader.IDE                = id_type;      // ID类型
    CAN_TxHeader.RTR                = CAN_RTR_DATA; // 发送的为数据
    CAN_TxHeader.DLC                = size;         // 数据长度为8字节
    CAN_TxHeader.TransmitGlobalTime = DISABLE;
    HAL_CAN_AddTxMessage(hcanx, &CAN_TxHeader, data, &mailbox);
}

int8_t bsp_can_driver_init(void* p_container,
                           int8_t (*pf_intcallback)(Can_rx_Data_t* pData)) {
    bsp_can_driver_t* p_canDriver = p_container;

    // interuption
    if (pf_intcallback == NULL) {
        return 0;
    }

    p_canDriver->interuption_interface.pf_intcallback = pf_intcallback;

    // bsp_usart_drive
    p_canDriver->pf_init     = bsp_can_driver_init;
    p_canDriver->pf_write    = bsp_can_driver_write;
    p_canDriver->pf_read     = bsp_can_driver_read;
    p_canDriver->pf_readInit = bsp_can_driver_RXInit;

    //

    return 0;
}
