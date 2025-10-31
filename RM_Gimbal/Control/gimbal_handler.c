/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               gimbal_handler.c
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
#include "bsp_dwt.h"
#include "gimbal_handler.h"
#include "Task_send.h"

/************************************宏定义*******************************************/


#define gimbal_TASK_PRIO osPriorityNormal // 优先级
#define gimbal_TASK_SIZE 2048

/***********************************数据声明******************************************/
static uint32_t DWT_CNT_Task;


/***********************************函数声明******************************************/

void gimbal_update_data(gimbal_control_t* gimbalData, shoot_control_t* shootData);
void omni_motorSetCurrent(gimbal_control_t gimbalData, shoot_control_t shootData);
void rudder_motorSetCurrent(gimbal_control_t gimbalData, shoot_control_t shootData);
/***********************************全局变量******************************************/
gimbal_handler_t gimbalHandler = {
    .initFlag = false,
};

/***********************************函数定义******************************************/
/*云台任务*/
void gimbalThread(void const* argument) {

#if GIMBAL != OMNI_GIMBAL_NEO

#endif

    uint32_t system_clock = osKernelGetTickCount();
    vTaskDelay(1000);

    while (1) {

        gimbal_update_data(&gimbalHandler.gimbalData, &gimbalHandler.shootData);
        gimbal_control(&gimbalHandler.gimbalData);
        shoot_control(&gimbalHandler.shootData);

#if GIMBAL == RUDDER_GIMBAL

        rudder_motorSetCurrent(gimbalHandler.gimbalData, gimbalHandler.shootData);
#else
        omni_motorSetCurrent(gimbalHandler.gimbalData, gimbalHandler.shootData);
#endif

        gimbalHandler.check.InfoUpdateFrame++;
        gimbalHandler.check.InfoUpdateFlag = 1;
        //  DWT_SysTimeUpdate();
        gimbalHandler.runTime_Task         = DWT_GetDeltaT((void*)&DWT_CNT_Task);
        system_clock += GIMBAL_TASK_DELAY_TIME;
        osDelayUntil(system_clock);
    }
}

/*
************************************************************************************************************************
*/

/**
 * @brief 云台状态数据更新
 * @param gimbalData 云台数据
 */
static int8_t gimbal_update_remote_mode(gimbal_control_t* gimbal_updateData, shoot_control_t* shoot_updateData) {
#if REMOTE == DR16_EN
    const uint8_t* const p_remote_PoleMode         = &remote_handler.remote_UseData.DR16.rc.PoleRight;
    const RemotePole_e remote_PoleAction_zoreForce = RemotePole_DOWN;
    const RemotePole_e remote_PoleAction_imu       = RemotePole_MID;
    const RemotePole_e remote_PoleAction_pc        = RemotePole_UP;
#else
    // 新遥控器
    const uint8_t* const p_remote_PoleMode             = &remote_handler.remote_UseData.ImgTmnLinkData.gear;
    const ImgTmmLinkPole_e remote_PoleAction_zoreForce = RemotePole_Left;
    const ImgTmmLinkPole_e remote_PoleAction_imu       = RemotePole_Mid;
    const ImgTmmLinkPole_e remote_PoleAction_pc        = RemotePole_Right;
#endif
    const KeyList_e remote_mouse_Right         = MOUSE_Right;
    const KeyList_e remote_mouse_Mid           = MOUSE_MID;
    const KeyAction_e remote_mouseAction_PRESS = KeyAction_PRESS;

    KeyList_e remote_key_X                     = KEY_X;
    KeyAction_e remote_keyAction_CLICK         = KeyAction_CLICK;

    KeyList_e remote_kill_key                  = KEY_R;
    KeyAction_e remote_kill_keyAction          = KeyAction_LONG_PRESS;
	
    if (remote_handler.pf_getPoleAction(*p_remote_PoleMode, remote_PoleAction_zoreForce)) {
        gimbal_updateData->gimbalMode = GIMBAL_MODE_ZERO_FORCE; // 右下停止
        shoot_updateData->shootMode   = zoreForceMode;
		
		gimbalHandler.gimbalData.pcData_interface.vx = 0;
		gimbalHandler.gimbalData.pcData_interface.vy = 0;
		gimbalHandler.gimbalData.pcData_interface.wz = 0;
		
		
		
		
		
		
    } else if (remote_handler.pf_getPoleAction(*p_remote_PoleMode, remote_PoleAction_imu)) {
        
		
		
		
		
		
#ifndef DEBUG_MODE
        if (gimbal_updateData->pcData_interface.identifyFlag == 1 &&
            (remote_handler.pf_getKeyMouseAction(remote_mouse_Right, remote_mouseAction_PRESS) ||
             remote_handler.pf_getKeyMouseAction(remote_mouse_Mid, remote_mouseAction_PRESS))) {
			gimbal_updateData->gimbalMode = GIMBAL_MODE_PC;
					  shoot_updateData->shootMode = shootEnMode_PC;			     
        } else {
#endif
			
            gimbal_updateData->gimbalMode = GIMBAL_MODE_IMU;
						shoot_updateData->shootMode = shootEnMode_IMU;
			
			
			
			
#ifndef DEBUG_MODE		
			
        }
#endif
		
		
		
		
		
		
    }

	else if (remote_handler.pf_getPoleAction(*p_remote_PoleMode, remote_PoleAction_pc)) {
	
#ifdef DEBUG_MODE		
				   			
            gimbal_updateData->gimbalMode = GIMBAL_MODE_IMU;
						shoot_updateData->shootMode = shootEnMode_IMU;
		
		
		
			
#else
			gimbal_updateData->gimbalMode = GIMBAL_MODE_PC;
					  shoot_updateData->shootMode = shootEnMode_PC;
#endif				
    }
		   
    // 掉头标志位更新
    if (remote_handler.pf_getKeyMouseAction(remote_key_X, remote_keyAction_CLICK)) {
        gimbal_updateData->remoteData_interface.turnFlag = 1;
    }

    if (remote_handler.pf_getKeyMouseAction(remote_kill_key, remote_kill_keyAction)) {
        NVIC_SystemReset();
    }
    return 0;
}
/*
************************************************************************************************************************
*/
/**
 * @brief 云台遥控数据更新
 */
static void gimbal_update_remote_moveValue(gimbal_control_t* updateData) {
#if REMOTE == DR16_EN
    const int16_t* p_remoteYawMouseValue   = &remote_handler.remote_UseData.DR16.mouse.x;
    const int16_t* p_remoteYawRCValue      = &remote_handler.remote_UseData.DR16.rc.LeftX;
    const int16_t* p_remotePitchMouseValue = &remote_handler.remote_UseData.DR16.mouse.y;
    const int16_t* p_remotePitchRCValue    = &remote_handler.remote_UseData.DR16.rc.LeftY;


    updateData->remoteData_interface.YawAngleAddValue =
        YAW_MOUSE_RATIO * (*p_remoteYawMouseValue) +
        YAW_RC_RATIO * (*p_remoteYawRCValue);
    updateData->remoteData_interface.PitchAngleAddValue =
        PITCH_MOUSE_RATIO * (*p_remotePitchMouseValue) +
        PITCH_RC_RATIO * (*p_remotePitchRCValue);
#else
    const int16_t* pImgTmnLinkYawMouseValue           = &remote_handler.remote_UseData.ImgTmnLinkData.axisX;
    const int16_t* pImgTmnLinkPitchMouseValue         = &remote_handler.remote_UseData.ImgTmnLinkData.axisY;
    const int16_t* pImgTmnLinkYawRCValue              = &remote_handler.remote_UseData.ImgTmnLinkData.ctrlStickHrznL;
    const int16_t* pImgTmnLinkPitchRCValue            = &remote_handler.remote_UseData.ImgTmnLinkData.ctrlStickVrtL;
    updateData->remoteData_interface.YawAngleAddValue = fp32_constrain(
        YAW_MOUSE_RATIO * (*pImgTmnLinkYawMouseValue) + YAW_RC_RATIO * (*pImgTmnLinkYawRCValue), -0.01f, 0.01f);
    updateData->remoteData_interface.PitchAngleAddValue =
        PITCH_MOUSE_RATIO * (*pImgTmnLinkPitchMouseValue) + PITCH_RC_RATIO * (*pImgTmnLinkPitchRCValue);
#endif
}
/*
************************************************************************************************************************
*/
/**
 * @brief 云台PC数据更新
 */
static void gimbal_update_pc_moveValue(gimbal_control_t* updateData) {
	
#ifdef DEBUG_MODE
	__packed float* const p_pcVx = &pc_handler.pc_rxMess.rx_data.vx;
	__packed float* const p_pcVy = &pc_handler.pc_rxMess.rx_data.vy;
	__packed float* const p_pcWz = &pc_handler.pc_rxMess.rx_data.wz;

	
	
#else
    __packed float* const p_pcYawValue      = &pc_handler.pc_rxMess.rx_data.targetYawAngle;
    __packed float* const p_pcPitchValue    = &pc_handler.pc_rxMess.rx_data.targetPitchAngle;
    __packed float* const p_pcYawAccel      = &pc_handler.pc_rxMess.rx_data.accelYaw;
    __packed float* const p_pcYawSpeed      = &pc_handler.pc_rxMess.rx_data.shoot_yaw_speed;
    __packed float* const p_pcPitchSpeed    = &pc_handler.pc_rxMess.rx_data.pitchSpeed;
    __packed float* const p_pcPitchAccel    = &pc_handler.pc_rxMess.rx_data.pitchAccel;
    updateData->pcData_interface.aimMode    = pc_handler.pc_txMess.tx_data.PC_state;

    uint8_t* p_pcOffline                    = &pc_handler.pc_check.OffLineFlag;
    uint8_t singleMode                      = pc_handler.pc_rxMess.rx_data.shootState;

    updateData->pcData_interface.singleMode = singleMode;


    // 识别到目标的情况下，赋值
    if (*p_pcYawValue >= -3.14f && *p_pcYawValue <= 3.14f && *p_pcOffline == 0x00 && *p_pcYawValue != 0) {

        // 如果PC发的值是无效值，判定为丢失目标
        updateData->pcData_interface.YawAngleValue   = *p_pcYawValue;
        updateData->pcData_interface.PitchAngleValue = *p_pcPitchValue;


        // 前馈赋值
#if 1
        updateData->pcData_interface.yawSpeed   = *p_pcYawSpeed;
        updateData->pcData_interface.yawAccel   = fp32_constrain(*p_pcYawAccel, -5, 5);
        updateData->pcData_interface.pitchSpeed = *p_pcPitchSpeed;
        updateData->pcData_interface.pitchAccel = fp32_constrain(*p_pcPitchAccel, -5, 5);

#elif 1
        // 关闭前馈
        updateData->pcData_interface.yawSpeed = 0;
        updateData->pcData_interface.yawAccel = 0;
#endif

        updateData->pcData_interface.identifyFlag = 1;

    } else {

        // 丢失目标
        if (singleMode == 0) {
            pc_handler.pc_rxMess.rx_data.fireFlag = 0;
        }
        updateData->pcData_interface.identifyFlag = 0;

        // 清空前馈
        updateData->pcData_interface.yawSpeed     = 0;
        updateData->pcData_interface.yawAccel     = 0;
        updateData->pcData_interface.pitchAccel   = 0;
        updateData->pcData_interface.pitchSpeed   = 0;
    }
	
#endif
}
/*
************************************************************************************************************************
*/
float delta_x;
static void gimbal_update_imu(gimbal_control_t* updateData) {
    float* p_RollRealSpeed                   = &imu_handler.imuData.roll_Speed;
    float* p_RollRealAngle                   = &imu_handler.imuData.roll_Angle;
    float* p_YawRealAngle                    = &imu_handler.imuData.Yaw_Angle;
    float* p_YawRealSpeed                    = &imu_handler.imuData.Yaw_Speed;
    updateData->imuData_interface.PitchAngle = *p_RollRealAngle;
    updateData->imuData_interface.PitchSpeed = *p_RollRealSpeed;
    updateData->imuData_interface.YawAngle   = -(*p_YawRealAngle);
    updateData->imuData_interface.YawSpeed   = -(*p_YawRealSpeed);
}

static void gimbal_update_chassis(gimbal_control_t* updateData) {
    __packed int16_t* p_chassisWZ          = &can_handler.gChassisData.chassisWZ;
    __packed int16_t* p_speedX              = &can_handler.gChassisData.SpeedX;
    __packed int16_t* p_speedY              = &can_handler.gChassisData.SpeedY;
    updateData->chassisData_interface.speed = Sqrt((float)(*p_speedX * *p_speedX + *p_speedY * *p_speedY)) / 1000;
    delta_x += gimbalHandler.runTime_Task * updateData->chassisData_interface.speed;
    if (updateData->chassisData_interface.chassisMode == CHASSIS_GYRO &&
        (updateData->chassisData_interface.speed < 0.1f)) {
        updateData->chassisData_interface.speed = 0;
    }
    /* updateData ->motorData_interface.YawRealAngle*/
    updateData->chassisData_interface.direction = atan((float)*p_speedY / *p_speedX) +
                                                  (*p_speedX < 0) * (*p_speedY > 0 ? 1 : -1) * PI +
                                                  updateData->motorData_interface.YawRealAngle;

    uint8_t* p_chassisMode                        = &can_handler.gChassisData.chassisMode;

    updateData->chassisData_interface.chassisMode = (chassis_mode_e)*p_chassisMode;
    updateData->chassisData_interface.WZSpeed     = (float)*p_chassisWZ / 100.0f;
}

/*
************************************************************************************************************************
*/
/**
 * @brief 射击事件更新
 */
uint8_t debugCnt;
static void gimbal_update_events(gimbal_mode_e gimbal_mode, shoot_events_e* shoot_event) {

    KeyList_e remote_poleLeft_Down         = poleLeft_Down;
    KeyList_e remote_polelLeft_Up          = poleLeft_Up;
    KeyAction_e remote_poleAction_CLICK    = KeyAction_CLICK;

    KeyList_e remote_mouse_left            = MOUSE_Left;
    KeyAction_e remote_mouseAction_Press   = KeyAction_PRESS;
    KeyAction_e remote_mouseAction_CLICK   = KeyAction_CLICK;

    KeyList_e remote_key_FUNC              = KEY_FUNC;
    KeyList_e remote_key_TRIGGER           = KEY_TRIGGER;
    KeyList_e remote_key_Q                 = KEY_Q;
    KeyAction_e remote_keyAction_CLICK     = KeyAction_CLICK;
    KeyAction_e remote_keyAction_LongPress = KeyAction_LONG_PRESS;

    static uint8_t lastEnShoot;
    static uint8_t pcLastEnShoot;

    // 默认没有事件
    *shoot_event = shoot_no_event;
    // 高优先级：关闭发射
    if (remote_handler.pf_getKeyMouseAction(remote_polelLeft_Up, remote_poleAction_CLICK)) {
        *shoot_event = remote_poleUp_clickEvent; // 拨杆上拨
    } else if (remote_handler.pf_getKeyMouseAction(remote_key_Q, remote_keyAction_CLICK)) {
        *shoot_event = remote_keyQ_clickEvent; // 按下Q
    } else if (remote_handler.pf_getKeyMouseAction(remote_key_FUNC, remote_keyAction_CLICK)) {
        *shoot_event = remote_keyFUNC_clickEvent; // Func键
    } else if (can_handler.g_referee_rxMessage.shoot_EnFlag == 1 && lastEnShoot == 0) {
        *shoot_event = remote_keyGame_startEvent;
    } else if (gimbal_mode == GIMBAL_MODE_PC) {
        if (remote_handler.pf_getKeyMouseAction(remote_mouse_left, remote_mouseAction_Press) &&
            pc_handler.pc_txMess.tx_data.PC_state <= 1) {
            *shoot_event = pc_remote_mouseLeft_pressEvent; // 鼠标左键按下
				
			
        } 
			#ifndef DEBUG_MODE	
				else if (pc_handler.pc_rxMess.rx_data.fireFlag == 1 &&
                   pc_handler.pc_rxMess.rx_data.shootState == continueShootState) {

            *shoot_event = pc_fire_countinueShoot_event; // pc连发标志

        } 	 
				else if (pc_handler.pc_rxMess.rx_data.fireFlag == 1 &&
                   pc_handler.pc_rxMess.rx_data.shootState == singleShootState &&
                   pc_handler.pc_txMess.tx_data.PC_state >= 2) {
            *shoot_event = pc_fire_singleShoot_FU_event; // pc单发标志
        }
				
        //		else if (pc_handler.pc_rxMess.rx_data.fireFlag == 1 &&
        //			pc_handler.pc_rxMess.rx_data.shootState == singleShootState
        //		           &&pc_handler.pc_txMess.tx_data.PC_state <= 1) {
        //            *shoot_event = pc_fire_countinueShoot_event; // pc单发标志
        //        }
		
	#endif
        else if (remote_handler.pf_getKeyMouseAction(remote_mouse_left, remote_mouseAction_CLICK) &&
                 pc_handler.pc_txMess.tx_data.PC_state >= 2) {
            *shoot_event = pc_remote_mouseLeft_clickEvent; // 鼠标左键点击
        } else if (remote_handler.pf_getKeyMouseAction(remote_key_TRIGGER, remote_keyAction_CLICK)) {
            *shoot_event = remote_keyREV_clickEvent;
        } else if (remote_handler.pf_getKeyMouseAction(remote_key_TRIGGER, remote_keyAction_LongPress)) {
            *shoot_event = remote_keyREV_longPressEvent;
        } else if (remote_handler.pf_getKeyMouseAction(remote_poleLeft_Down, remote_keyAction_CLICK)) {
            *shoot_event = remote_poleDown_clickEvent;
        } 
		
					#ifndef DEBUG_MODE	
				#if 1
				else if (pc_handler.pc_rxMess.rx_data.shootState == singleShootState) {
            if (pc_handler.pc_rxMess.rx_data.fireFlag == 1 && pcLastEnShoot == 0) {
                *shoot_event = pc_fire_singleShoot_event; // pc单发标志
                debugCnt++;
            }
				#else
						else if (pc_handler.pc_rxMess.rx_data.shootState == singleShootState) {
            if (pc_handler.pc_rxMess.rx_data.fireFlag == 1 && pcLastEnShoot == 0) {
               debugCnt++;
						if(can_handler.g_referee_rxMessage.heat_limit - can_handler.g_referee_rxMessage.heat > 80){
            *shoot_event = pc_fire_countinueShoot_event; // pc连发
						}else{
						*shoot_event = pc_fire_singleShoot_event;//PC单发
					}
            }	
						
				#endif
        }
		
			#endif
    } else {
        if (remote_handler.pf_getKeyMouseAction(remote_mouse_left, remote_mouseAction_Press)) {
            *shoot_event = remote_mouseLeft_pressEvent;
        } else if (remote_handler.pf_getKeyMouseAction(remote_poleLeft_Down, remote_keyAction_CLICK)) {
            *shoot_event = remote_poleDown_clickEvent;
        } else if (remote_handler.pf_getKeyMouseAction(remote_poleLeft_Down, remote_keyAction_LongPress)) {
            *shoot_event = remote_poleDown_longPressEvent;
        } else if (remote_handler.pf_getKeyMouseAction(remote_key_TRIGGER, remote_keyAction_CLICK)) {
            *shoot_event = remote_keyREV_clickEvent;
        } else if (remote_handler.pf_getKeyMouseAction(remote_key_TRIGGER, remote_keyAction_LongPress)) {
            *shoot_event = remote_keyREV_longPressEvent;
        }
    }
	
    lastEnShoot   = can_handler.g_referee_rxMessage.shoot_EnFlag;
	
	#ifndef DEBUG_MODE
    pcLastEnShoot = pc_handler.pc_rxMess.rx_data.fireFlag;

	#endif
}


/*
************************************************************************************************************************
*/
/**
 * @brief 云台电机数据更新
 */
static void gimbal_update_motors(gimbal_control_t* gimbal_updateData, shoot_control_t* shoot_updateData) {
    float* p_MotorYawRealSpeed  = &can_handler.g_M6020.speedRadianS;
    uint16_t* p_MotorYawRealEcd = &can_handler.g_M6020.ecd;
#if GIMBAL == RUDDER_GIMBAL
    float* p_MotorPitchRealAngle = &can_handler.g_CyberGear.cyberGearMeasure.angle;
    float* p_MotorPitchRealSpeed = &can_handler.g_CyberGear.cyberGearMeasure.gyro;
#else
    float* p_MotorPitchRealAngle = &can_handler.g_DM4310.para.pos; // 弧度制
    float* p_MotorPitchRealSpeed = &can_handler.g_DM4310.para.vel;
#endif
    float* p_MotorFireRealSpeed_1    = &can_handler.g_M3508s[0].speedRadianS;
    float* p_MotorFireRealSpeed_2    = &can_handler.g_M3508s[1].speedRadianS;
    int16_t* p_MotorFricCurrentFdb_1 = &can_handler.g_M3508s[0].current;
    int16_t* p_MotorFricCurrentFdb_2 = &can_handler.g_M3508s[1].current;
    float* p_MotorTriggerRealSpeed   = &can_handler.g_M2006.speedRadianS;
    float* p_MotorTriggerRealAngle   = &can_handler.g_M2006.realAngle;
// 1号电机转速为正
#if GIMBAL == RUDDER_GIMBAL
    shoot_updateData->motorData_interface.FireRealSpeed[0]  = -*p_MotorFireRealSpeed_1;
    shoot_updateData->motorData_interface.FireRealSpeed[1]  = -*p_MotorFireRealSpeed_2;
    shoot_updateData->motorData_interface.TriggerRealAngle  = -*p_MotorTriggerRealAngle;
    shoot_updateData->motorData_interface.TriggerRealSpeed  = -*p_MotorTriggerRealSpeed;

#else
    shoot_updateData->motorData_interface.FireRealSpeed[0] = *p_MotorFireRealSpeed_1;
    shoot_updateData->motorData_interface.FireRealSpeed[1] = *p_MotorFireRealSpeed_2;
    shoot_updateData->motorData_interface.TriggerRealAngle = -*p_MotorTriggerRealAngle;
    shoot_updateData->motorData_interface.TriggerRealSpeed = -*p_MotorTriggerRealSpeed;

#endif
    shoot_updateData->motorData_interface.FricCurrentFdb[0] = *p_MotorFricCurrentFdb_1;
    shoot_updateData->motorData_interface.FricCurrentFdb[0] = *p_MotorFricCurrentFdb_2;
    gimbal_updateData->motorData_interface.YawRealAngle =
    G_GIMBAL_YAW_ECD_TO_RAD * (*p_MotorYawRealEcd - G_GIMBAL_YAW_OFFSET_ECD);
    gimbal_updateData->motorData_interface.YawRealSpeed   = *p_MotorYawRealSpeed;
    gimbal_updateData->motorData_interface.PitchRealAngle = *p_MotorPitchRealAngle;
    gimbal_updateData->motorData_interface.PitchRealSpeed = *p_MotorPitchRealSpeed;
}



/*
************************************************************************************************************************
*/

/**
 *@brief 射击裁判系统数据更新
 *
 * @param updateData
 */
static void gimbal_update_referee(shoot_control_t* updateData) {

    updateData->refereeData_interface.shootHeatLimit       = can_handler.g_referee_rxMessage.heat_limit;
    updateData->refereeData_interface.shootHeat            = can_handler.g_referee_rxMessage.heat;
    updateData->refereeData_interface.shootCoolingValue    = can_handler.g_referee_rxMessage.cooling_value;
    updateData->refereeData_interface.shootBulletRealSpeed = can_handler.g_referee_rxMessage.fireSpeed.fire_speed_value;
}

void gimbal_update_data(gimbal_control_t* gimbalData, shoot_control_t* shootData) {
    gimbal_update_remote_mode(gimbalData, shootData);
    gimbal_update_remote_moveValue(gimbalData);
    gimbal_update_pc_moveValue(gimbalData);
    gimbal_update_motors(gimbalData, shootData);
    gimbal_update_imu(gimbalData);
    gimbal_update_chassis(gimbalData);

    gimbal_update_events(gimbalData->gimbalMode, &shootData->event);
    gimbal_update_referee(shootData);
}

/*
************************************************************************************************************************
*/

/**
 *@brief 发送电机控制数据
 *
 */
#define SWEEP_MODE 0

int16_t excitation;
void rudder_motorSetCurrent(gimbal_control_t gimbalData, shoot_control_t shootData) {

#if SWEEP_MODE
    static gimbal_mode_e lastMode;
#endif

    uint8_t* p_yawMotorTemp = &can_handler.g_M6020.temperate;

    if (gimbalData.gimbalMode == GIMBAL_MODE_ZERO_FORCE) {
        bsp_can_handler_CAN2_setM6020sCurrent(0, 0, 0, 0);
        bspCANHandlerCAN1DisableCyberGear();
    } else {

#if SWEEP_MODE
        static uint32_t startTime;

        if (lastMode == GIMBAL_MODE_ZERO_FORCE) {
            startTime = xTaskGetTickCount();
        }

        float t                                      = (float)(xTaskGetTickCount() - startTime) / 1000;

        excitation                                   = sweepSin(25000, 0, 0, 10, 120, t);
        gimbalData.motorData_interface.YawOutCurrent = excitation;

#endif


        if (*p_yawMotorTemp < 50) {
            bsp_can_handler_CAN2_setM6020sCurrent(gimbalData.motorData_interface.YawOutCurrent, 0, 0, 0);
        } else {
            bsp_can_handler_CAN2_setM6020sCurrent(0, 0, 0, 0);
        }
        if (bspCANHandlerCAN1GetCyberGearState() == 0) {
            bspCANHandlerCAN1EnableCyberGear();
        }
        gimbalData.motorData_interface.PitchTargrtAngle =
            gimbalData.controlData.PitchAngleValueSet - gimbalData.motorData_interface.PitchRelativeAngle;

#if 1
        bspCANHandlerCAN1CyberGearMoveCtrl(
            gimbalData.motorData_interface.PitchTargrtAngle, 0,
            gimbalData.controlData.pitchMitPID.kp,
            gimbalData.controlData.pitchMitPID.kd, // 150
            gimbalData.controlData.extraPitchCurrent + gimbalData.controlData.PitchAnglePID.Output);
#elif 1
        bspCANHandlerCAN1CyberGearMoveCtrl(gimbalData.motorData_interface.PitchTargrtAngle, 0, 0, 0, // 150
                                           gimbalData.controlData.extraPitchCurrent);
#elif 1
        float kAngle          = 1.0f / 30000;
        static uint16_t count = 0;
        static int8_t sign;
        if (count > 30000) {
            sign = -1;
        }
        if (count < 1) {
            sign = 1;
        }

        count += sign * 1;

        gimbalData.motorData_interface.PitchTargrtAngle = -0.1f - gimbalData.motorData_interface.PitchRelativeAngle;


        bspCANHandlerCAN1CyberGearMoveCtrl(gimbalData.motorData_interface.PitchTargrtAngle, 0,
                                           gimbalData.controlData.pitchMitPID.kp, gimbalData.controlData.pitchMitPID.kd,
                                           0);
#endif
    }
    bsp_can_handler_CAN1_setDJIMotorShootCurrent(-shootData.motorData_interface.FireOutCurrent[0],
                                                 -shootData.motorData_interface.FireOutCurrent[1],
                                                 -shootData.motorData_interface.TriggerOutCurrent);
#if SWEEP_MODE
    lastMode = gimbalData.gimbalMode;
#endif
}

void omni_motorSetCurrent(gimbal_control_t gimbalData, shoot_control_t shootData) {
#if SWEEP_MODE
    static gimbal_mode_e lastMode;
#endif /* SWEEP_MODE */
    if (gimbalData.gimbalMode == GIMBAL_MODE_ZERO_FORCE) {
        bsp_can_handler_CAN2_setM6020sCurrent(0, 0, 0, 0);
        bsp_can_handler_CAN1_disableDM4310();
    } else {


#if SWEEP_MODE
        static uint32_t startTime;

        if (lastMode == GIMBAL_MODE_ZERO_FORCE) {
            startTime = xTaskGetTickCount();
        }

        float t                                      = (float)(xTaskGetTickCount() - startTime) / 1000;

        excitation                                   = sweepSin(8000, 0, 0, 3, 120, t);
        gimbalData.motorData_interface.YawOutCurrent = excitation;

#endif


        bsp_can_handler_CAN2_setM6020sCurrent(gimbalData.motorData_interface.YawOutCurrent, 0, 0, 0);
        bsp_can_handler_CAN1_enableDM4310();
        bsp_can_handler_CAN1_cleanDM4310Err();
    }

    gimbalData.motorData_interface.PitchTargrtAngle =
        gimbalData.controlData.PitchAngleValueSet - gimbalData.motorData_interface.PitchRelativeAngle;
if(gimbalData.controlData.functionSwitch.pitchPcCompSwitch == 0) {
    bsp_can_handler_CAN1_setDM4310MIT(gimbalData.motorData_interface.PitchTargrtAngle, 0,
                                      gimbalData.controlData.pitchMitPID.kp, gimbalData.controlData.pitchMitPID.kd,
                                      gimbalData.controlData.extraPitchCurrent +
                                          gimbalData.controlData.PitchAnglePID.Output);
} else {
    bsp_can_handler_CAN1_setDM4310MIT(

	gimbalData.motorData_interface.PitchTargrtAngle, 
		#ifndef DEBUG_MODE
	gimbalData.pcData_interface.pitchSpeed,
	#else
	0,
	#endif
                                      gimbalData.controlData.pitchMitPID.kp, gimbalData.controlData.pitchMitPID.kd,
                                      gimbalData.controlData.extraPitchCurrent +
                                          gimbalData.controlData.PitchAnglePID.Output + gimbalData.controlData.pitchMitPID.accelK *
	#ifndef DEBUG_MODE
	gimbalData.pcData_interface.pitchAccel
	#else
	0
	#endif
	);
	
}
#if 0
    bsp_can_handler_CAN1_setDM4310MIT(gimbalData.motorData_interface.PitchTargrtAngle, 0,
                                      gimbalData.controlData.pitchMitPID.kp, gimbalData.controlData.pitchMitPID.kd, 0);
#elif 0
    bsp_can_handler_CAN1_setDM4310MIT(0, 0, 0, 0, gimbalData.controlData.extraPitchCurrent);
#endif

    bsp_can_handler_CAN1_setDJIMotorsCurrent(shootData.motorData_interface.FireOutCurrent[0],
                                             shootData.motorData_interface.FireOutCurrent[1],
                                             -shootData.motorData_interface.TriggerOutCurrent, 0);
#if SWEEP_MODE
    lastMode = gimbalData.gimbalMode;
#endif
}

/*
************************************************************************************************************************
*/

int8_t gimbal_handler_Init(void) {
    if (false != gimbalHandler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */

    /* 2,Init  queue                            */

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)gimbalThread, "gimbalThreadhandle", gimbal_TASK_SIZE, &gimbalHandler,
                              gimbal_TASK_PRIO, &gimbalHandler.ThreadHandle)) {


        return 0;
    }

    /* 5, Init                            */

    gimbal_control_init(&gimbalHandler.gimbalData);
    shoot_control_init(&gimbalHandler.shootData);

    gimbalHandler.initFlag = true;
    return 0;
}
void bsp_gimbal_handler_onlineCheck(void) {

    if (gimbalHandler.check.InfoUpdateFrame < 1) {
        gimbalHandler.check.OffLineFlag = 1; // 离线了
    }

    else {
        gimbalHandler.check.OffLineFlag = 0; // 未离线
    }

    gimbalHandler.check.InfoUpdateFrame = 0;
}
