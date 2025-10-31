/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_cap_handler.c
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
#include "bsp_cap_handler.h"
#include "bsp_dwt.h"
#include "protocol.h"

/************************************宏定义*******************************************/
#define CAP_HUART        &huart1

#define CAP_QUEUE_MAX    8

#define CAP_TASK_PRIO_TX osPriorityAboveNormal // 优先级
#define CAP_STK_SIZE_TX  256                   // 任务堆栈大小
#define CAP_TASK_PRIO_RX osPriorityAboveNormal // 优先级
#define CAP_STK_SIZE_RX  256                   // 任务堆栈大小
/***********************************数据声明******************************************/

static uint32_t DWT_CNT_txThread;
static uint32_t DWT_CNT_rxThread;
/***********************************函数声明******************************************/



/***********************************全局变量******************************************/



/***********************************函数定义******************************************/




/*******************************用户数据定义************************************/
static cap_rx_array_t cap_rxbuf;

int8_t bsp_cap_handler_send(float realPower, uint16_t maxPower, uint16_t realBuffer, uint16_t maxBuffer, uint8_t enFlag,
                            uint8_t resetFlag, uint8_t superFlag);

static void Cap_txThread(void* argument);
static void Cap_rxThread(void* argument);
static int8_t bsp_cap_driver_callback(uint8_t* pData);
static int8_t bsp_cap_driver_usartInit(void);
static int8_t bsp_cap_driver_usartDeInit(void);
static int8_t bsp_cap_driver_usartWtire(uint8_t* pData, uint16_t size);
int8_t bsp_cap_hanlder_IRQHandler(void);
int8_t cap_handler_init(void);
void bsp_cap_handler_onlineCheck(void);
/***********************************接口赋值************************************/
static bsp_cap_driver_t bsp_cap_driver;
static bsp_usart_driver_t cap_usartDriver;

bsp_cap_handler_t cap_handler = {
    .initFlag       = false,
    .txQueueHandle  = NULL,
    .rxQueueHandle  = NULL,
    .txThreadHandle = NULL,
    .rxThreadHandle = NULL,
    .pf_init        = cap_handler_init,
    .pf_read        = bsp_cap_hanlder_IRQHandler,
    .pf_write       = bsp_cap_handler_send,
    .pf_check       = bsp_cap_handler_onlineCheck,
};
/*******************************************************************************/

int8_t cap_handler_init(void) {
    if (false != cap_handler.initFlag) {
        return 0;
    }
    /* 1,Init  mutex                            */

    /* 2,Init  queue                            */
    cap_handler.txQueueHandle = xQueueCreate(CAP_QUEUE_MAX, sizeof(cap_tx_array_t));
    cap_handler.rxQueueHandle = xQueueCreate(CAP_QUEUE_MAX, sizeof(cap_rx_array_t));
    if (!cap_handler.txQueueHandle || !cap_handler.rxQueueHandle) {
        // can't create handler_queue

        return 0;
    }
    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)Cap_txThread, "cap_txThreadhandle", CAP_STK_SIZE_TX, &cap_handler,
                              CAP_TASK_PRIO_TX, &cap_handler.txThreadHandle) ||
        pdPASS != xTaskCreate((TaskFunction_t)Cap_rxThread, "cap_rxThreadhandle", CAP_STK_SIZE_RX, &cap_handler,
                              CAP_TASK_PRIO_RX, &cap_handler.rxThreadHandle)) {
        return 0;
    }


    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
    bsp_usart_driver_init(&cap_usartDriver, bsp_cap_driver_callback);
    // 5,2 bsp_cap_drice
    bsp_cap_driver_init(&bsp_cap_driver, bsp_cap_driver_usartInit, bsp_cap_driver_usartDeInit,
                        bsp_cap_driver_usartWtire, append_crc8_check_sum, append_crc16_check_sum,
                        verify_crc16_check_sum);
    cap_handler.initFlag = true;
    return 0;
}

int8_t bsp_cap_handler_send(float realPower, uint16_t maxPower, uint16_t realBuffer, uint16_t maxBuffer, uint8_t enFlag,
                            uint8_t resetFlag, uint8_t superFlag) {
    if (cap_handler.initFlag == false) {

        // 打印

        // return NRF_ERROR_INVALID_STATE;
    }
    if (cap_handler.txQueueHandle != NULL) {

        bsp_cap_driver.pf_write(&bsp_cap_driver, &cap_handler.cap_txMess, realPower, maxPower, realBuffer, maxBuffer,
                                enFlag, resetFlag, superFlag);
    }
    return 0;
}



static void Cap_txThread(void* argument) {
    BaseType_t xResult         = {0};
    bsp_cap_handler_t* handler = (bsp_cap_handler_t*)argument;
    cap_tx_array_t cap_txMess;

    while (1) {
        // 打印（Cap_txThread working）

        // 挂起多少秒

        // 1.喂狗

        // 2.获取消息队列
        xResult = xQueueReceive(handler->txQueueHandle, &cap_txMess,
                                portMAX_DELAY); // 挂起
        if (pdPASS == xResult) {

// 3.发送消息
#if 0
		 while(HAL_UART_GetState(CAP_HUART) == HAL_UART_STATE_BUSY);

										 HAL_UART_Transmit_DMA(CAP_HUART,pData,size);

										//osDelay(20);
#else
            cap_usartDriver.pf_write(CAP_HUART, cap_txMess, CAP_TX_BUFFER);
#endif

            handler->txQueneLen_wait = uxQueueMessagesWaiting(handler->txQueueHandle);
            handler->txQueneLen_idle = uxQueueSpacesAvailable(handler->txQueueHandle);

            handler->runTime_txThread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        }
    }
}
static void Cap_rxThread(void* argument) {
    BaseType_t xResult         = {0};
    bsp_cap_handler_t* handler = (bsp_cap_handler_t*)argument;

    cap_rx_array_t cap_rxArray = {0};
    while (1) {

        // 获取消息队列
        xResult = xQueueReceive(handler->rxQueueHandle, &cap_rxArray,
                                portMAX_DELAY); // 挂起
        if (pdPASS == xResult) {
            // 对消息进行处理

            bsp_cap_driver.pf_read(&bsp_cap_driver, cap_rxArray, &handler->cap_rxMess.capPower,&handler->cap_rxMess.chassisPower,
                                   &handler->cap_rxMess.voltage, &handler->cap_rxMess.errorFlag,
                                   &handler->cap_rxMess.lowVFlag, &handler->cap_rxMess.highVFlag);

            // 帧率统计，数据更新标志位
            handler->cap_check.InfoUpdateFrame++;
            handler->cap_check.InfoUpdateFlag = 1;
            handler->rxQueneLen_wait          = uxQueueMessagesWaiting(handler->rxQueueHandle);
            handler->rxQueneLen_idle          = uxQueueSpacesAvailable(handler->rxQueueHandle);

            handler->runTime_rxThread = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
        }
    }
}


int8_t bsp_cap_driver_usartInit(void) {

    cap_usartDriver.pf_readInit(CAP_HUART, cap_rxbuf, CAP_RX_BUFFER);
    return 0;
}
int8_t bsp_cap_hanlder_IRQHandler() {
    cap_usartDriver.pf_IRQHandler(&cap_usartDriver, CAP_HUART, cap_rxbuf, CAP_RX_BUFFER);
    return 0;
}
int8_t bsp_cap_driver_callback(uint8_t* pData) {
    if (cap_handler.initFlag == false) {

        // 打印

        return 0;
    }
    if (cap_handler.rxQueueHandle != NULL) {
        if (pdPASS != xQueueSendToBackFromISR(cap_handler.rxQueueHandle, (void*)pData, 0)) {

            return 0;
        }
    }
    return 1;
}
int8_t bsp_cap_driver_usartDeInit(void) { return 0; }
int8_t bsp_cap_driver_usartWtire(uint8_t* pData, uint16_t size) {
    if (pdPASS != xQueueSend(cap_handler.txQueueHandle, (void*)pData, (TickType_t)0)) {

        //  ret = NRF_ERROR_RESOURCES;
    }
    return 0;
}

void bsp_cap_handler_onlineCheck(void) {
    if (cap_handler.cap_check.InfoUpdateFrame < 1) {
        cap_handler.cap_check.OffLineFlag = 1;
    } else {
        cap_handler.cap_check.OffLineFlag = 0;
    }
    cap_handler.cap_check.InfoUpdateFrame = 0;
}
