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
#ifndef __CHASSIS_HANDLER_H
#define __CHASSIS_HANDLER_H





/************************************头文件*******************************************/
#include "1_Handler/Bsp-PwrMeter-Handler.h"
#include "1_Handler/Bsp-Rng-Handler.h"
#include "1_Handler/bsp_can_handler.h"
#include "1_Handler/bsp_cap_handler.h"
#include "1_Handler/bsp_imu_handler.h"
#include "1_Handler/bsp_referee_handler.h"
#include "1_Handler/bsp_remote_handler.h"
#include "chassis_control.h"
#include "power_control.h"





/************************************宏定义*******************************************/


// 摇杆阈值
#define RC_FORWARDBACK_VALUE    G_RC_FORWARDBACK_VALUE
#define RC_RIGHTLEFT_VALUE      G_RC_RIGHTLEFT_VALUE

// 遥控器前进摇杆（max 660）转化成车体前进速度（m/s）的比例
#define CHASSIS_RC_VX_RATIO     G_CHASSIS_RC_VX_RATIO
// 遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define CHASSIS_RC_VY_RATIO     G_CHASSIS_RC_VY_RATIO
// 遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define CHASSIS_RC_WZ_RATIO     G_CHASSIS_RC_WZ_RATIO
// 电机编码值转化成角度值（2*PI/8192）
#define MOTOR_YAW_ECD_TO_RAD    G_MOTOR_YAW_ECD_TO_RAD
#define MOTOR_RUDDER_ECD_TO_RAD G_MOTOR_RUDDER_ECD_TO_RAD
// 电机码盘值最大以及中值
#define HALF_ECD_RANGE          G_HALF_ECD_RANGE
#define ECD_RANGE               G_ECD_RANGE

/***********************************接口数据声明**************************************/



typedef __packed struct {
    __packed struct {
        uint32_t capEnFlag    : 1;
        uint32_t capUseFlag   : 1;
        uint32_t capSuperFlag : 1;
    } capFlag;
    uint32_t assaultFlag  : 1;
    uint32_t powerUseFlag : 1;
    uint32_t woundedFlag  : 1;
    uint32_t autoGyroFlag : 1;
    __packed struct {                    // 调车可修改的标志位
        uint32_t powerControlSwitch : 1; // 功率控制

        uint32_t woundedSwitch      : 1;
        uint32_t assaultSwitch      : 1;
        uint32_t autoGyroSwitch     : 1; // 自动陀螺
        uint32_t dynamicGyroSwtich  : 1; // 动态陀螺
    } adjustSwitch;
    __packed struct {
        uint32_t capEnOpenFlag    : 1; // 电容开关
        uint32_t capUseOpenFlag   : 1; // 电容使用调试
        uint32_t capSuperOpenFlag : 1; // 电容调试飞坡
        uint32_t woundedEnFlag    : 1; // 强制开启受击打模式
				uint32_t autoGyroEnFlag   :1;
    } adjustFlag;
} functionFlag_t;

typedef struct {
    chassis_controlData_t chassis_controlData;
    __packed functionFlag_t functionFlag;

} chassis_Data_t;

typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} chassis_check_t;

typedef struct {
    // 此线程是否初始化的标志位
    uint8_t initFlag;
    // 堆栈内存历史最小值
    UBaseType_t RAM_Task;
    // 任务运行的时间

    float runTime_Task;
    // 此线程用到的全局变量
    chassis_Data_t chassisData;
    chassis_check_t chassis_check;


    // 此线程所用消息队列


    // 此线程的任务句柄
    TaskHandle_t chassisThreadHandle;

    // 此线程的子线程的任务句柄

    // 此线程的函数接口
    int8_t (*pf_init)(void);

} chassis_handler_t;

extern void bsp_chassis_handler_onlineCheck(void);
extern chassis_handler_t chassisHandler;
#endif // __CHASSIS_HANDLER_H
