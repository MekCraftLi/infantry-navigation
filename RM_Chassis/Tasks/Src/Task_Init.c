/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               Task_Init.c
** @author:
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/



/************************************头文件*******************************************/
#include "1_Handler/Bsp-PwrMeter-Handler.h"
#include "1_Handler/Bsp-Rng-Handler.h"
#include "1_Handler/Bsp-UserIntf-Handler.h"
#include "1_Handler/bsp_can_handler.h"
#include "1_Handler/bsp_cap_handler.h"
#include "1_Handler/bsp_error_handler.h"
#include "1_Handler/bsp_imu_handler.h"
#include "1_Handler/bsp_referee_handler.h"
#include "1_Handler/bsp_remote_handler.h"
// #include "1_Handler/bsp_ui_handler.h"
#include "1_Handler/Bsp-UI-Handler.h"
#include "1_Handler/bsp_imu_handler.h"
#include "Task_Init.h"
#include "chassis_handler.h"



#include "init.h"

/************************************宏定义*******************************************/



/***********************************数据声明******************************************/



/***********************************函数声明******************************************/

/***********************************全局变量******************************************/



/***********************************函数定义******************************************/
void initTask(void const* argument) {
    // 进入临界段
    taskENTER_CRITICAL();
    /*裁判系统初始化*/
    referee_handler.pf_init();
    cap_handler.pf_init();
    bsp_imu_handler_init();

    bspRNGHandlerInit();
    bspPwrMeterHandlerInit();

    bsp_can_handler_init();
    remote_handler.pf_init(&can_handler.can2RemoteQueueHandle);
    /*底盘控制初始化*/
    bspUIHandlerInit();

    errorHandler.pf_init();
    chassisHandler.pf_init();
    // 退出临界段
    taskEXIT_CRITICAL();
    vTaskDelete(NULL); // 删除当前任务。
}
