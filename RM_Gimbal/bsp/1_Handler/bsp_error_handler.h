/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_sound_handler.h
** @author:             Li WenHao
** @date:               2024-07-11
** @version:            V0.0
** @brief:
**         参考重庆三峡学院开源
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-11
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/
#ifndef __BSP_ERROR_HANDLER_H
#define __BSP_ERROR_HANDLER_H


/************************************头文件*******************************************/
#include "Buzzer/bsp_buzzer_driver.h"
#include "Freertos.h"
#include "task.h"
#include "semphr.h"
#include "cmsis_os.h"
#include "event_groups.h"
#include "limits.h"
/************************************宏定义*******************************************/
//#define



/***********************************接口数据声明**************************************/
typedef enum {
	//云台
	remoteOffLine = 0, //遥控器_1
	gimbalOffLine ,//控制任务_2
	pcOffLine,//自瞄_3
	imuOffLine,//IMU_4
	canOffLine_1,//CAN1_5
	canOffLine_2,//CAN2_6
	MotorFireOffLine,//摩擦轮_7
	MotorTriggerOffLine,//拨弹盘_8
	MotorPitchOffLine,//P轴_9
	MotorYawOffLine,//YAW轴_10
	errorFlagNum,
}errorFlag_t;

typedef struct
{
     //线程是否初始化的标志位
    uint8_t   initFlag;

    //任务运行的时间
    
    float runTime_Thread;
    //用到的全局变量

    //所用消息队列

    //任务句柄

    TaskHandle_t   ThreadHandle;
	
    //子线程的任务句柄
    int8_t (*pf_init)(void );

	
} bsp_error_handler_t;

/***********************************接口函数声明**************************************/

extern bsp_error_handler_t errorHandler;
/*************************************************************************************/



#endif	 // __BSP_BUZZER_DRIVER_H 
