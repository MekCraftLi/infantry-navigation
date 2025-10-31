/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               gimbal_control_handler.c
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
#include "gimbal_control_handler.h"



/************************************宏定义*******************************************/




/***********************************数据声明******************************************/
static gimbal_control_t gimbalControl;


/***********************************函数声明******************************************/
void gimbal_control_handler_init(gimbal_Data_t* controlData);
void gimbal_control_update(gimbal_Data_t* controlData);
void gimbal_getTargetAngle(gimbal_Data_t* controlData);
void gimbal_setTargetAngle(gimbal_Data_t* controlData);
void gimbal_motorControlPID(gimbal_Data_t* controlData);
/***********************************全局变量******************************************/



/***********************************函数定义******************************************/

static void gimbal_control_dataInit(gimbal_Data_t* controlData) {
    gimbalControl.pf_dataInit(&controlData->motorYawAnglePID, &controlData->motorYawSpeedPID,
                              &controlData->motorPitchAnglePID, &controlData->motorPitchSpeedPID,
                              &controlData->motorData.motorPitchMaxAngle, &controlData->motorData.motorPitchMinAngle,
                              &controlData->motorData.motorYawOffsetEcd, &controlData->deltaPitchFilter);
}

void gimbal_control_handler_init(gimbal_Data_t* controlData) {

    gimbal_control_init(&gimbalControl);
    gimbal_control_dataInit(controlData);
}

void gimbal_control_update(gimbal_Data_t* controlData) {
    gimbalControl.pf_mode_update(&controlData->gimbal_mode, controlData->gimbal_events);
}

void gimbal_getTargetAngle(gimbal_Data_t* controlData) {
    gimbalControl.pf_targetAngle_get(
        controlData->gimbal_mode, controlData->motorData.motorYawRealAngle, controlData->motorData.motorPitchRealAngle,
        // 安装原因，电机角度与云台角度正负相反
        controlData->motorData.motorPitchRelativeAngle, controlData->remoteData.YawAngleAddValue,
        -controlData->remoteData.PitchAngleAddValue, controlData->pcData.YawAngleValue,
        controlData->pcData.PitchAngleValue, &controlData->YawAngleSet, &controlData->PitchAngleSet,
        controlData->motorData.motorPitchRealMoreThanRelative);
}

void gimbal_setTargetAngle(gimbal_Data_t* controlData) {
    gimbalControl.pf_turnMove(controlData->gimbal_events, controlData->motorData.motorYawRealAngle,
                              &controlData->YawAngleSet);

    gimbalControl.pf_targetAngle_set(controlData->gimbal_mode, controlData->motorData.motorPitchMaxAngle,
                                     controlData->motorData.motorPitchMinAngle, controlData->YawAngleSet,
                                     controlData->PitchAngleSet, &controlData->motorData.motorYawTargetAngle,
                                     &controlData->motorData.motorPitchTargetAngle);
}

void gimbal_motorControlPID(gimbal_Data_t* controlData) {
    gimbalControl.pf_motorPID_control(
        controlData->gimbal_mode, &controlData->motorData.motorYawOutCurrent,
        &controlData->motorData.motorPitchOutCurrent, &controlData->motorYawAnglePID,
        controlData->motorData.motorYawRealAngle, controlData->motorData.motorYawTargetAngle,
        &controlData->motorYawSpeedPID, controlData->motorData.motorYawRealSpeed,
        &controlData->motorData.motorYawTargetSpeed, &controlData->motorPitchAnglePID,
        controlData->motorData.motorPitchRealAngle, controlData->motorData.motorPitchTargetAngle,
        &controlData->motorPitchSpeedPID, controlData->motorData.motorPitchRealSpeed,
        &controlData->motorData.motorPitchTargetSpeed, controlData->chassisData.chassisYawSpeed,
        controlData->pcData.YawAfter2ms, controlData->pcData.YawAfter4ms, controlData->chassisData.chassisMode);
}
