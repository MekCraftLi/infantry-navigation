/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_cap_handler.h
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
                          下层文件：bsp_usart_driver.h
                                    bsp_cap_driver.h

                          线程A:将裁判系统的值发送给电容

                          线程B:不断接收电容的值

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
#ifndef __BSP_CAP_HANDLER_H
#define __BSP_CAP_HANDLER_H





/************************************头文件*******************************************/
#include "CAP/bsp_cap_driver.h"
#include "Freertos.h"
#include "USART/bsp_usart_driver.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"



/************************************宏定义*******************************************/




/***********************************接口数据声明**************************************/
extern UART_HandleTypeDef huart1;

typedef struct {

    float capPower;     // 电容输出功率
    float voltage;      // 电容电压
    float chassisPower; // 底盘功率
    uint8_t errorFlag;  // 错误标志位
    uint8_t lowVFlag;   // 低电压标志位
    uint8_t highVFlag;  // 超电压标志位
} cap_userRxMess_t;

typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} cap_check_t;

typedef struct {
    // 线程是否初始化的标志位
    uint8_t initFlag;
    // 堆栈内存历史最小值
    UBaseType_t RAM_txThread;
    UBaseType_t RAM_rxThread;
    // 任务运行的时间

    float runTime_txThread;
    float runTime_rxThread;
    // 用到的全局变量
    cap_userRxMess_t cap_rxMess;
    Cap_tx_data_t cap_txMess;
    cap_check_t cap_check;


    // 所用消息队列
    QueueHandle_t txQueueHandle;
    QueueHandle_t rxQueueHandle;

    uint32_t rxQueneLen_wait;
    uint32_t rxQueneLen_idle;
    uint32_t txQueneLen_wait;
    uint32_t txQueneLen_idle;

    // 任务句柄
    TaskHandle_t txThreadHandle;
    TaskHandle_t rxThreadHandle;
    // 子线程的任务句柄

    // 函数接口
    int8_t (*pf_init)(void);
    int8_t (*pf_read)(void);
    int8_t (*pf_write)(float realPower, uint16_t maxPower, uint16_t realBuffer, uint16_t maxBuffer, uint8_t enFlag,
                       uint8_t resetFlag, uint8_t superFlag);
    void (*pf_check)(void);
} bsp_cap_handler_t;

extern bsp_cap_handler_t cap_handler;

/***********************************接口函数声明**************************************/


/*************************************************************************************/


#endif // __BSP_CAP_HANDLER_H
