/**
 ***********************************************************************************************************************
 * @file           : Bsp-PwrMeter-Handler.h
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




/* Define to prevent recursive inclusion -----------------------------------------------------------------------------*/

#ifndef __BSP_PWRMETER_HANDLER_H__
#define __BSP_PWRMETER_HANDLER_H__




/*-------- includes --------------------------------------------------------------------------------------------------*/

#include "../PwrMeter/Bsp-PwrMeter-Driver.h"
#include "../USART/bsp_usart_driver.h"
#include "Freertos.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>





/*-------- typedef ---------------------------------------------------------------------------------------------------*/




typedef struct {
    // 线程是否初始化的标志位
    uint8_t initFlag;
    // 堆栈内存历史最小值
    UBaseType_t RAM_rxThread;
    // 任务运行的时间

    float runTime_rxThread1;

    // 用到的全局变量
    PowerDataTypeDef powerData;


    // 所用消息队列
    uint32_t rxQueneLen_wait;
    uint32_t rxQueneLen_idle;
    QueueHandle_t rxQueueHandle;
    // 任务句柄

    TaskHandle_t rxThreadHandle;
    // 子线程的任务句柄
} PwrMeterTypeDef;





/*-------- define ----------------------------------------------------------------------------------------------------*/

#define PWR_METER_HUART &huart3




/*-------- macro -----------------------------------------------------------------------------------------------------*/





/*-------- variables -------------------------------------------------------------------------------------------------*/

extern PwrMeterTypeDef pwrMeterHandler;




/*-------- function prototypes ---------------------------------------------------------------------------------------*/

int8_t bspPwrMeterHandlerInit(void);
int8_t bspUsartDriverSend(uint8_t* pData);

extern int8_t bspPwrMeterHanlderIRQHandler(void);


#endif /* __BSP_PWRMETER_HANDLER_H__ */
