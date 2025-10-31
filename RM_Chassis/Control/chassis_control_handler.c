/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               chassis_control_handler.c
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
#include "chassis_control_handler.h"



/************************************宏定义*******************************************/




/***********************************数据声明******************************************/
static chassis_control_t chassisControl;


/***********************************函数声明******************************************/
void chassis_control_handler_init(chassis_Data_t* controlData);
void chassis_control_update(chassis_Data_t* controlData);
void chassis_getRealSpeed(chassis_Data_t* controlData);
void chassis_getTargetSpeed(chassis_Data_t* controlData);
void chassis_setTargetSpeed(chassis_Data_t* controlData);
void chassis_setTargetMotorValue(chassis_Data_t* controlData);
void chassis_motorControlPID(chassis_Data_t* controlData);
/***********************************全局变量******************************************/



/***********************************函数定义******************************************/

void chassis_control_handler_init(chassis_Data_t* controlData) {

    chassis_control_init(&chassisControl);
    chassis_control_dataInit(controlData);
}
void chassis_control_update(chassis_Data_t* controlData) {
#if CHASSIS == OMNI_CHASSIS_NEO
    chassisControl.pf_getRelativeAngle(
        &controlData->realRelativeAngle,
        controlData->motorData.motorYawRealAngle);
#else
	    chassisControl.pf_getRelativeAngle(
        &controlData->realRelativeAngle,
        controlData->motorData.motorYawRealAngle);

#endif

    chassisControl.pf_mode_update(&controlData->chassis_mode,
                                  controlData->remoteData.updateModeEvent);
}
void chassis_getRealSpeed(chassis_Data_t* controlData) {
#if CHASSIS != RUDDER_CHASSIS
    chassisControl.pf_omni_realSpeed_get(
        controlData->chassis_mode, controlData->motorData.motorDriveRealSpeed,
        &controlData->realVX, &controlData->realVY, &controlData->realWZ,
        controlData->realRelativeAngle);
#else
    chassisControl.pf_rudder_realSpeed_get(
        controlData->motorData.motorRudderRealAngle,
        controlData->motorData.motorDriveRealSpeed,
        controlData->motorData.motorDriveTargetSpeed, &controlData->realVX,
        &controlData->realVY, &controlData->realWZ);

#endif
}

void chassis_getTargetSpeed(chassis_Data_t* controlData) {
    chassisControl.pf_targetSpeed_get(
        controlData->remoteData.move_ForwardBack_flag,
        controlData->remoteData.move_RightLeft_flag,
        controlData->remoteData.VXValue, controlData->remoteData.VYValue,
        controlData->remoteData.WZValue, &controlData->VXValueSet,
        &controlData->VYValueSet, &controlData->WZValueSet,
        &controlData->vx_ramp, &controlData->vy_ramp,
        controlData->targetVX_addTime, controlData->targetVY_addTime,
        controlData->targetVX_reduceTime, controlData->targetVY_reduceTime);
}

void chassis_setTargetSpeed(chassis_Data_t* controlData) {

    chassisControl.pf_targetSpeed_set(
        controlData->chassis_mode, controlData->realRelativeAngle,
        &controlData->targetRelativeAngle, controlData->VXValueSet,
        controlData->VYValueSet, controlData->WZValueSet, &controlData->wz_ramp,
        controlData->realWZ, &controlData->chassis_follow_angle_pid,
        &controlData->targetVX, &controlData->targetVY, &controlData->targetWZ,
        &controlData->motorData.motorYawOffsetEcd,
        controlData->targetWZ_addTime, controlData->targetWZ_reduceTime, &controlData->chassis_x_pid,&controlData->chassis_y_pid ,controlData->realVX, controlData->realVY, controlData->realWZ);
    chassisControl.pf_targetSpeed_Limit(
        controlData->chassis_mode, &controlData->targetVX,
        controlData->targetVX_Limit, &controlData->targetVY,
        controlData->targetVY_Limit, &controlData->targetWZ,
        controlData->targetWZ_Limit);
}
void chassis_setTargetMotorValue(chassis_Data_t* controlData) {
#if CHASSIS != RUDDER_CHASSIS
    chassisControl.pf_omni_motorSpeed_calculate(
        controlData->chassis_mode, controlData->targetVX, controlData->targetVY,
        controlData->targetWZ, controlData->motorData.motorDriveTargetSpeed,
	    controlData->motorData.motorDriveRealSpeed,
	    controlData->realRelativeAngle);
#else
    chassisControl.pf_rudder_motorSpeed_calculate(
        controlData->chassis_mode, controlData->targetVX, controlData->targetVY,
        controlData->targetWZ, controlData->motorData.motorDriveTargetSpeed,
        controlData->motorData.motorRudderTargetAngle);
    chassisControl.pf_brake_control(
        controlData->chassis_mode,
        controlData->motorData.motorRudderTargetAngle,
        controlData->motorData.motorRudderRealAngle, controlData->realVX,
        controlData->realVY, controlData->realWZ, controlData->targetVX,
        controlData->targetVY, controlData->targetWZ);

    chassisControl.pf_rudderAngle_selection(
        controlData->motorData.motorRudderRealAngle,
        controlData->motorData.motorRudderTargetAngle,
        controlData->motorData.motorDriveTargetSpeed);
#endif
}
void chassis_motorControlPID(chassis_Data_t* controlData) {
    chassisControl.pf_motorPID_control(
        controlData->chassis_mode, controlData->motor_rudder_angle_pid,
        controlData->motorData.motorRudderRealAngle,
        controlData->motorData.motorRudderTargetAngle,
        controlData->motor_rudder_speed_pid,
        controlData->motorData.motorRudderRealSpeed,
        controlData->motorData.motorRudderTargetSpeed,
        controlData->motor_drive_speed_pid,
        controlData->motorData.motorDriveRealSpeed,
        controlData->motorData.motorDriveTargetSpeed,
        controlData->motorData.motorDriveOutCurrent,
        controlData->motorData.motorRudderOutCurrent);
}
void chassis_getTargetPower(chassis_Data_t* controlData)
{
	chassisControl.pf_targetpower_get( controlData->remoteData.move_ForwardBack_flag,
						controlData->remoteData.move_RightLeft_flag,
								controlData->gOOdPower.chassisPowerMax, 
	                            &controlData->gOOdPower.chassisPowerSet,
								&controlData->gOOdPower.power_ramp);
}
