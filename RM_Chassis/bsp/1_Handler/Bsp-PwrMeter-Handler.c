/**
 ***********************************************************************************************************************
 * @file           : Bsp-PwrMeter-Handler.c
 * @brief          : 功率计线程
 * @author         : 李嘉豪
 * @date           : 2025-04-06
 ***********************************************************************************************************************
 * @attention
 *
 * None
 *
 ***********************************************************************************************************************
 **/




/* ------- includes --------------------------------------------------------------------------------------------------*/

#include "Bsp-PwrMeter-Handler.h"
#include "bsp_dwt.h"




/* ------- typedef ---------------------------------------------------------------------------------------------------*/





/* ------- define ----------------------------------------------------------------------------------------------------*/

#define PWR_METER_QUEUE_MAX    16
#define PWR_METER_RX_BUF_LEN   128
#define PWR_METER_TASK_PRIO_RX osPriorityBelowNormal // 优先级
#define PWR_METER_STK_SIZE_RX  192              // 任务堆栈大小
#define PWR_METER_RX_MESS_LEN  0

/* ------- macro -----------------------------------------------------------------------------------------------------*/





/* ------- variables -------------------------------------------------------------------------------------------------*/

PwrMeterTypeDef pwrMeterHandler;
static uint8_t pwrMeterRxbuf[2][PWR_METER_RX_BUF_LEN];
static bsp_usart_driver_t pwrMeterUsartDriver;
static bspPwrMeterDriverTypeDef pwrMeterDriver;
static uint32_t DWT_CNT_rxThread;




/* ------- function prototypes ---------------------------------------------------------------------------------------*/

static int8_t bspUsartDriverSend(uint8_t* pData);
static int8_t bspPwrMeterDriverUsartInit(void);
static int8_t bspPwrMeterDriverUsartDeInit(void);
static void pwrMeterRxThread(void*);




/* ------- function implement ----------------------------------------------------------------------------------------*/

/**
 * @brief  电流计处理初始化
 * @param  void
 * @retval 0 初始化成功
 */
int8_t bspPwrMeterHandlerInit(void) {

    if (false != pwrMeterHandler.initFlag) {
        return 0;
    }
    /* 1,Init  mutex                            */

    /* 2,Init  queue                            */

    pwrMeterHandler.rxQueueHandle = xQueueCreate(PWR_METER_QUEUE_MAX, sizeof(PwrMeterArrTypeDef));

    if (!pwrMeterHandler.rxQueueHandle) {
        // can't create handler_queue

       
        return 0;
    }
    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)pwrMeterRxThread, "pwrMeterRxThreadHandler", PWR_METER_STK_SIZE_RX,
                              &pwrMeterHandler, PWR_METER_TASK_PRIO_RX, &pwrMeterHandler.rxThreadHandle)


    ) {
    

        vQueueDelete(pwrMeterHandler.rxQueueHandle);
        return 0;
    }

    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
    bsp_usart_driver_init(&pwrMeterUsartDriver, bspUsartDriverSend);
    // 5,2 bsp_cap_drice
    bspPwrMeterDriverInit(&pwrMeterDriver, bspPwrMeterDriverUsartInit, bspPwrMeterDriverUsartDeInit);
    pwrMeterHandler.initFlag = true;

    return 0;
}

void pwrMeterRxThread(void* argument) {
    BaseType_t xResult;
    PwrMeterTypeDef* handler = (PwrMeterTypeDef*)argument;
    PwrMeterArrTypeDef pwrDataQueue;

    while (1) {
        // 获取消息队列
        xResult = xQueueReceive(handler->rxQueueHandle, &pwrDataQueue,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {
            // 对消息进行处理
            pwrMeterDriver.pf_read(pwrDataQueue, &handler->powerData);
            // 帧率统计，数据更新标志位
            handler->rxQueneLen_wait     = uxQueueMessagesWaiting(handler->rxQueueHandle);
            handler->rxQueneLen_idle    = uxQueueSpacesAvailable(handler->rxQueueHandle);
         
            handler->runTime_rxThread1 = DWT_GetDeltaT((void*)&DWT_CNT_rxThread); // 任务运行的时间
        }
    }
}

/**
 * @brief 发送数据到功率计处理函数
 * @param pData 发送的数据
 */
int8_t bspUsartDriverSend(uint8_t* pData) {
    if (pwrMeterHandler.initFlag == false) {
        // 打印
        return -1;
    }
    if (pwrMeterHandler.rxQueueHandle != NULL) {
        if (pdPASS != xQueueSendToBackFromISR(pwrMeterHandler.rxQueueHandle, (void*)pData, 0)) {
            return -1;
        }
    }
    return 0;
}

int8_t bspPwrMeterDriverUsartInit(void) {
    pwrMeterUsartDriver.pf_readFullDoubleInit(PWR_METER_HUART, pwrMeterRxbuf[0], pwrMeterRxbuf[1],
                                              PWR_METER_RX_BUF_LEN);
    return 0;
}

int8_t bspPwrMeterDriverUsartDeInit(void) { return 0; }

int8_t bspPwrMeterHanlderIRQHandler(void) {
    pwrMeterUsartDriver.pf_fulldoubleIRQHandler(&pwrMeterUsartDriver, PWR_METER_HUART, pwrMeterRxbuf[0],
                                                pwrMeterRxbuf[1], PWR_METER_RX_BUF_LEN, PWR_METER_RX_MESS_LEN);
    return 0;
}
