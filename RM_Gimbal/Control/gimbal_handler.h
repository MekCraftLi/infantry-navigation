/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               chassis_handler.h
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
#ifndef __GIMBAL_HANDLER_H
#define __GIMBAL_HANDLER_H





/************************************头文件*******************************************/
#include "1_Handler/bsp_remote_handler.h"
#include "1_Handler/bsp_can_handler.h"
#include "1_Handler/bsp_pc_handler.h"
#include "1_Handler/bsp_CyberGear_handler.h"
#include "gimbal_control.h"
#include "shoot_control.h"
#include "1_Handler/bsp_imu_handler.h"

/************************************宏定义*******************************************/
//#define

// 遥控器与鼠标灵敏度（正负号代表方向）
#define YAW_MOUSE_RATIO       G_YAW_MOUSE_RATIO
#define YAW_RC_RATIO          G_YAW_RC_RATIO
#define PITCH_MOUSE_RATIO     G_PITCH_MOUSE_RATIO
#define PITCH_RC_RATIO        G_PITCH_RC_RATIO

/***********************************接口数据声明**************************************/
typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} gimbal_check_t;

typedef struct
{
    //此线程是否初始化的标志位
    uint8_t   initFlag;
    //堆栈内存历史最小值
    UBaseType_t RAM_Task;
    //任务运行的时间

    float runTime_Task;
    //此线程用到的全局变量
    gimbal_control_t gimbalData;
    shoot_control_t shootData;
	  gimbal_check_t check;
    //此线程所用消息队列


    //此线程的任务句柄
    TaskHandle_t   ThreadHandle;

    //此线程的子线程的任务句柄
		

} gimbal_handler_t;

extern gimbal_handler_t gimbalHandler;


/***********************************接口函数声明**************************************/

extern int8_t gimbal_handler_Init(void);
extern void bsp_gimbal_handler_onlineCheck(void);
/*************************************************************************************/



#endif   // __CHASSIS_HANDLER_H 


