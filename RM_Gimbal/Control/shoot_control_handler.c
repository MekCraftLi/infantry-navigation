/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               shoot_control_handler.c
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
#include "shoot_control_handler.h"



/************************************宏定义*******************************************/

/***********************************数据声明******************************************/


/***********************************函数声明******************************************/

/***********************************全局变量******************************************/



/***********************************函数定义******************************************/

void shoot_control_handler_init(shoot_Data_t* controlData)
{
    shoot_dataInit(controlData->motorData.motorFireTargetSpeed,
                   & controlData->motorFricSpeedPID_1, & controlData->motorFricSpeedPID_2,
                   & controlData->motorTriggerAnglePID,
                   & controlData->motorTriggerSpeedPID);

}

void shoot_control_handler_control(shoot_Data_t* controlData)
{
    shoot_control((uint8_t*) & controlData->shoot_mode, controlData->shoot_event,
                  & controlData->motorFricSpeedPID_1, & controlData->motorFricSpeedPID_2,
                  & controlData->motorTriggerAnglePID,
                  & controlData->motorTriggerSpeedPID,
                  controlData->motorData.motorFireRealSpeed,
                  controlData->motorData.motorFireTargetSpeed,
                  controlData->motorData.motorFireOutCurrent,
                  controlData->motorData.motorTriggerRealSpeed,
                  & controlData->motorData.motorTriggerTargetSpeed,
                  controlData->motorData.motorTriggerRealAngle,
                  & controlData->motorData.motorTriggerTargetAngle,
                  & controlData->motorData.motorTriggerOutCurrent,
                  controlData->refereeData.shootHeatLimit,
                  controlData->refereeData.shootHeat,
                  controlData->refereeData.shootCoolingValue,
                  & controlData->blockCheck, &controlData->caliCheck,controlData->refereeData.shootBulletRealSpeed,
                  & controlData->BulletSpeed_slidAvgFilter);

}
