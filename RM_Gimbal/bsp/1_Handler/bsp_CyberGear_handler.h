/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_referee_handler.h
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
#ifndef __BSP_CYBERGEAR_HANDLER_H
#define __BSP_CYBERGEAR_HANDLER_H



/************************************头文件*******************************************/
#include "Freertos.h"
#include "MCyberGear/bsp_CyberGear_driver.h"
#include "USART/bsp_usart_driver.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"



/************************************宏定义*******************************************/



/***********************************接口数据声明**************************************/
typedef struct {
    // 线程是否初始化的标志位
    uint8_t initFlag;
    // 通讯接口
    UART_HandleTypeDef* huartx;

    // 任务运行的时间

    float runTime_rxThread;
    float runTime_txThread;
    // 用到的全局变量
    MotorCyberGears_t g_MotorCyberGear;


    // 所用消息队列
    QueueHandle_t rxQueueHandle;
    QueueHandle_t txQueueHandle;
    // 信号量
    SemaphoreHandle_t updateSemaphoreHandle;

    // 任务句柄
    TaskHandle_t txThreadHandle;
    TaskHandle_t rxThreadHandle;
    // 子线程的任务句柄

} bsp_CyberGear_handler_t;

extern bsp_CyberGear_handler_t CyberGear_handler;


/***********************************接口函数声明**************************************/
extern int8_t bsp_CyberGear_handler_init(void);
extern int8_t bsp_CyberGear_handler_Motorenable(void);
extern int8_t bsp_CyberGear_hanlder_IRQHandler(void);
extern int8_t bsp_CyberGear_hanlder_MotorCurrentSet(float Current);
extern void bsp_CyberGear_handler_onlineCheck(void);
int8_t bsp_CyberGear_handler_enable(void);
int8_t bsp_CyberGear_handler_disable(void);
int8_t bsp_CyberGear_handler_MotorMoveCtrl(float pos, float kp, float kd, float torque);
int8_t bsp_CyberGear_handler_Read(void);
/*************************************************************************************/



#endif // __BSP_REFEREE_HANDLER_H
