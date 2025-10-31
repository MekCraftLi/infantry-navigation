/******************************** Copyright (h)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               gimbal_control_handler.h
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
#ifndef __GIMBAL_CONTROL_HANDLER_H
#define __GIMBAL_CONTROL_HANDLER_H

/************************************头文件*******************************************/
#include "gimbal_control.h"



/************************************宏定义*******************************************/
// #define



/***********************************接口数据声明**************************************/
typedef struct {
    gimbal_mode_e gimbal_mode;
    gimbal_events_e gimbal_events;
    struct {
        float YawAngleAddValue;
        float PitchAngleAddValue;
    } remoteData;
    struct {
        float YawAngleValue;
        float PitchAngleValue;
		float YawAfter2ms;
		float YawAfter4ms;
    } pcData;
    struct {
        float motorPitchMaxAngle;
        float motorPitchMinAngle;
        float motorPitchRealAngle;
        float motorPitchRelativeAngle;
        float motorPitchRealSpeed;
        float motorPitchTargetSpeed;
        float motorPitchTargetAngle;
        float motorPitchOutCurrent;
        float motorPitchRealMoreThanRelative;

        float motorYawRealSpeed;
        float motorYawRealAngle;
        float motorYawTargetSpeed;
        float motorYawTargetAngle;
        float motorYawOutCurrent;
        uint32_t motorYawOffsetEcd; // 标定编码值
    } motorData;

    struct {
        float chassisYawSpeed;
        float chassisMode;
    } chassisData;

   

    PID_t motorYawAnglePID;
    PID_t motorYawSpeedPID;

    PID_t motorPitchAnglePID;
    PID_t motorPitchSpeedPID;


    float YawAngleSet;
    float PitchAngleSet;

} gimbal_Data_t;


/***********************************接口函数声明**************************************/

extern void gimbal_control_handler_init(gimbal_Data_t* controlData);
extern void gimbal_control_update(gimbal_Data_t* controlData);
extern void gimbal_getTargetAngle(gimbal_Data_t* controlData);
extern void gimbal_setTargetAngle(gimbal_Data_t* controlData);
extern void gimbal_motorControlPID(gimbal_Data_t* controlData);


/*************************************************************************************/



#endif // __gimbal_CONTROL_HANDLER_H
