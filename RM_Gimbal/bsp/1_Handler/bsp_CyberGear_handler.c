/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_CyberGear_handler.c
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
#include "bsp_CyberGear_handler.h"
#include "bsp_dwt.h"
#include <stdlib.h>


/************************************宏定义*******************************************/
#define CyberGear_ID           127
#define CyberGear_Master_ID    0
#define CyberGear_QueueMax     8

#define CyberGear_TASK_PRIO_RX osPriorityAboveNormal // 优先级
#define CyberGear_STK_SIZE_RX  128                   // 任务堆栈大小
#define CyberGear_TASK_PRIO_TX osPriorityAboveNormal // 优先级
#define CyberGear_STK_SIZE_TX  128

#define CAN_CYBERGEAR          1
/***********************************数据声明******************************************/
static CyberGear_rx_array_t CyberGear_rxbuf[2];
static bsp_CyberGear_driver_t CyberGearDriver;

static bsp_usart_driver_t CyberGear_usartDriver;
static uint32_t DWT_CNT_rxThread;
static uint32_t DWT_CNT_txThread;
/***********************************函数声明******************************************/


/***********************************全局变量******************************************/
bsp_CyberGear_handler_t CyberGear_handler = {
    .initFlag = false,
    .huartx   = &huart1,
};

/***********************************函数定义******************************************/


#if CAN_CYBERGEAR == 0
int8_t bsp_CyberGear_handler_MotorCtrl(uint8_t id, float pos, float spd, float kp, float kd, float torque) {
    CyberGearDriver.pf_moveCtrl(&CyberGearDriver, id, pos, spd, kp, kd, torque);
    return 0;
}


int8_t bsp_CyberGear_handler_enable(void) {
    if (CyberGear_handler.g_MotorCyberGear.state != 2) {
        CyberGearDriver.pf_enable(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
    }

    return 0;
}

int8_t bsp_CyberGear_handler_disable(void) {
    if (CyberGear_handler.g_MotorCyberGear.state != 0) {
        CyberGearDriver.pf_disable(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
    }
    return 0;
}

int8_t bsp_CyberGear_handler_Motorenable(void) {
    CyberGearDriver.pf_enable(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
    vTaskDelay(10);
    CyberGear_handler.g_MotorCyberGear.cyberGearMeasure.angle = 100.0f;

    CyberGearDriver.pf_setRunMode(&CyberGearDriver, CyberGear_ID, CyberGear_Master_ID, 3);
    vTaskDelay(10);
    do {
        CyberGearDriver.pf_setZero(&CyberGearDriver, CyberGear_ID, CyberGear_Master_ID);
        vTaskDelay(10);

    } while (abs(CyberGear_handler.g_MotorCyberGear.cyberGearMeasure.angle) > 0.01f);


    return 0;
}

int8_t bsp_CyberGear_handler_Read(void) {
    if (CyberGear_handler.g_MotorCyberGear.runMode != 3)
        ;
    CyberGearDriver.pf_paramRead(&CyberGearDriver, CyberGear_ID, CyberGear_Master_ID, 0x7005);

    return 0;
}

int8_t bsp_CyberGear_hanlder_MotorCurrentSet(float Current) {
    CyberGearDriver.pf_currentSet(&CyberGearDriver, CyberGear_ID, CyberGear_Master_ID, Current);
    return 0;
}

int8_t bsp_CyberGear_handler_MotorMoveCtrl(float pos, float kp, float kd, float torque) {
    CyberGearDriver.pf_moveCtrl(&CyberGearDriver, CyberGear_ID, pos, 0.0f, kp, kd, torque);
    return 0;
}

int8_t bsp_CyberGear_hanlder_IRQHandler(void) {
    CyberGear_usartDriver.pf_fulldoubleIRQHandler(&CyberGear_usartDriver, CyberGear_handler.huartx, CyberGear_rxbuf[0],
                                                  CyberGear_rxbuf[1], CyberGear_RX_BUF_NUM, CyberGear_RX_DATA_NUM);
    return 0;
}

int8_t bsp_CyberGear_driver_callback(uint8_t* pData) {
    if (CyberGear_handler.initFlag == false) {

        // 打印

        return 0;
    }

    if (CyberGear_handler.rxQueueHandle != NULL) {

        if (pdPASS != xQueueSendToBackFromISR(CyberGear_handler.rxQueueHandle, (void*)pData, 0)) {
            return 0;
        }
    }

    return 1;
}


int8_t bsp_CyberGear_driver_usartInit(void) {
    CyberGear_usartDriver.pf_readFullDoubleInit(CyberGear_handler.huartx, CyberGear_rxbuf[0], CyberGear_rxbuf[1],
                                                CyberGear_RX_BUF_NUM);
    return 0;
}

int8_t bsp_CyberGear_driver_usartDeInit(void) { return 0; }

int8_t bsp_CyberGear_driver_usartWtire(uint8_t* pData, uint16_t size) {
    if (CyberGear_handler.initFlag == false) {

        // 打印

        return 0;
    }


    if (pdPASS != xQueueSend(CyberGear_handler.txQueueHandle, (void*)pData, (TickType_t)0)) {

        //  ret = NRF_ERROR_RESOURCES;
    }

    return 0;
}

void bsp_CyberGear_handler_onlineCheck(void) {
    if (CyberGear_handler.g_MotorCyberGear.InfoUpdateFrame < 1) {
        CyberGear_handler.g_MotorCyberGear.OffLineFlag = 1;
    }

    else {
        CyberGear_handler.g_MotorCyberGear.OffLineFlag = 0;
    }

    CyberGear_handler.g_MotorCyberGear.InfoUpdateFrame = 0;
}

static void CyberGear_rxThread(void* argument) {
    BaseType_t xResult               = {0};
    bsp_CyberGear_handler_t* handler = (bsp_CyberGear_handler_t*)argument;

    CyberGear_rx_array_t CyberGear_rxArray;

    while (1) {
        // 获取消息队列
        xResult = xQueueReceive(handler->rxQueueHandle, &CyberGear_rxArray,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {

            // 对消息进行处理
            CyberGearDriver.pf_read(CyberGear_rxArray, &handler->g_MotorCyberGear);

            // 帧率统计，数据更新标志位
            handler->g_MotorCyberGear.InfoUpdateFrame++;
            handler->g_MotorCyberGear.InfoUpdateFlag = 1;

            handler->runTime_rxThread = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
        }
    }
}

static void CyberGear_txThread(void* argument) {
    BaseType_t xResult               = {0};
    bsp_CyberGear_handler_t* handler = (bsp_CyberGear_handler_t*)argument;
    CyberGear_tx_array_t CyberGear_txArray;

    while (1) {
        // 打印（Cap_txThread working）

        // 挂起多少秒

        // 1.喂狗

        // 2.获取消息队列
        xResult = xQueueReceive(handler->txQueueHandle, &CyberGear_txArray,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {

            // 3.发送消息
            CyberGear_usartDriver.pf_write_DMA(handler->huartx, CyberGear_txArray, CyberGear_TX_DATA_NUM);

            handler->runTime_txThread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        }
    }
}

int8_t bsp_CyberGear_handler_init(void) {
    if (false != CyberGear_handler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */


    /* 2,Init  queue                            */

    CyberGear_handler.rxQueueHandle = xQueueCreate(CyberGear_QueueMax, sizeof(CyberGear_rx_array_t));
    CyberGear_handler.txQueueHandle = xQueueCreate(CyberGear_QueueMax, sizeof(CyberGear_tx_array_t));

    if (!CyberGear_handler.rxQueueHandle || !CyberGear_handler.txQueueHandle) {
        // can't create handler_queue

        return 0;
    }

    /* Init  Semaphore                           */

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)CyberGear_rxThread, "CyberGear_rxThreadhandle", CyberGear_STK_SIZE_RX,
                              &CyberGear_handler, CyberGear_TASK_PRIO_RX, &CyberGear_handler.rxThreadHandle) ||
        pdPASS != xTaskCreate((TaskFunction_t)CyberGear_txThread, "CyberGear_txThreadhandle", CyberGear_STK_SIZE_TX,
                              &CyberGear_handler, CyberGear_TASK_PRIO_TX, &CyberGear_handler.txThreadHandle)) {

        vQueueDelete(CyberGear_handler.rxQueueHandle);

        return 0;
    }


    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
    bsp_usart_driver_init(&CyberGear_usartDriver, bsp_CyberGear_driver_callback);
    // 5,2 bsp_cap_drice
    bsp_CyberGear_driver_init(&CyberGearDriver, bsp_CyberGear_driver_usartInit, bsp_CyberGear_driver_usartDeInit,
                              bsp_CyberGear_driver_usartWtire);
    CyberGear_handler.initFlag = true;
    return 0;
}

#endif
