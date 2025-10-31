/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               chassis_handler.c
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
#include "chassis_handler.h"
#include "init.h"



/************************************宏定义*******************************************/
// #define
#define CHASSIS_TASK_PRIO_RX osPriorityAboveNormal // 优先级
#define CHASSIS_STK_SIZE_RX  2048

/***********************************数据声明******************************************/
static uint32_t DWT_CNT_Task;
const uint8_t rudderOrder_arry[4] = {2, 3, 0, 1}; // 轮子的排列顺序
const uint8_t rudderOrder_arry_back[4] = {0, 1, 2, 3}; // 轮子的排列顺序
const uint8_t omniOrder_arry[4]   = {2, 3, 0, 1}; // 轮子的排列顺序
/***********************************函数声明******************************************/
void chassis_update_data(chassis_Data_t* chassisData);
void chassis_FunctionFlag_update(chassis_Data_t* chassisData);
void chassis_powerLimit(chassis_Data_t* chassisData);
void omni_motorSetCurrent(chassis_Data_t* chassisData);
void rudder_motorSetCurrent(chassis_Data_t* chassisData);
int8_t chassis_handler_Init(void);
/***********************************全局变量******************************************/
chassis_handler_t chassisHandler = {
    .initFlag = false,
    .pf_init  = chassis_handler_Init,
};
extern KalmanFilter_od_t KF_vx,KF_vy;
/***********************************函数定义******************************************/
/*底盘任务*/
/*
------------------------------------------------------------------------------------------------------------------------
 */
void chassisThread(void const* argument) {
    /*任务计时*/
    uint32_t chassis_clock = osKernelGetTickCount();
    vTaskDelay(2000);

    while (1) {
        /* 底盘数据更新 */
        chassis_update_data(&chassisHandler.chassisData);

        /* 标志位更新 */
        chassis_FunctionFlag_update(&chassisHandler.chassisData);
#if CHASSIS != RUDDER_CHASSIS

        /* 全向轮解算 */
        chassis_omni_control(&chassisHandler.chassisData.chassis_controlData);
#else
        /* 舵轮解算 */
        chassis_rudder_control(&chassisHandler.chassisData.chassis_controlData);
#endif

        /* 功率控制*/
        chassis_powerLimit(&chassisHandler.chassisData);


#if CHASSIS != RUDDER_CHASSIS
        /* 全向轮电机控制 */
        omni_motorSetCurrent(&chassisHandler.chassisData);
#else
        /* 舵步全向轮控制 */
        rudder_motorSetCurrent(&chassisHandler.chassisData);
#endif
	
#if CHASSIS == OMNI_CHASSIS_NEO
     bsp_can_handler_CAN2_SendChassisData(chassisHandler.chassisData.chassis_controlData.control_imuData.Speed_Z,
                                          chassisHandler.chassisData.chassis_controlData.chassisState.moveMode,KF_vx.x_hat, KF_vy.x_hat);
#else
     bsp_can_handler_CAN2_SendChassisData(chassisHandler.chassisData.chassis_controlData.control_imuData.Speed_Z,
                                          chassisHandler.chassisData.chassis_controlData.chassisState.moveMode, chassisHandler.chassisData.chassis_controlData.controlData.realVX , chassisHandler.chassisData.chassis_controlData.controlData.realVY);
#endif
														 
																						 

        chassisHandler.runTime_Task = DWT_GetDeltaT((void*)&DWT_CNT_Task);
        // 帧率统计，数据更新标志位
        chassisHandler.chassis_check.InfoUpdateFrame++;
        chassisHandler.chassis_check.InfoUpdateFlag = 1;
        chassis_clock += CHASSIS_TASK_DELAY_TIME;
        osDelayUntil(chassis_clock);
    }
}

/*********************************遥控器更新*************************************/

/*
------------------------------------------------------------------------------------------------------------------------
 */

/**
 *@brief 底盘受伤状态下小陀螺自动开启
 *
 * @param chassisData
 */

void autoGyroUnderAttack(chassis_Data_t* chassisData) {

    static float startTime           = 0;

    // 1.受伤标志位置一，如果不是小陀螺模式自动开小陀螺
    // 2.如果是小陀螺模式，或者已经开启过小陀螺，不再进自动小陀螺

    if (chassisData->functionFlag.woundedFlag == 1 && chassisData->functionFlag.capFlag.capUseFlag == 0 
				&& chassisData->chassis_controlData.chassisState.movePose ==  CHASSIS_FAIL && chassisData->functionFlag.assaultFlag == 0){
        if (chassisData->functionFlag.autoGyroFlag == 0) {
                if (chassisData->chassis_controlData.chassisState.moveMode   != CHASSIS_GYRO) {
                    chassisData->chassis_controlData.chassisState.moveMode   = CHASSIS_GYRO;
                    chassisData->functionFlag.autoGyroFlag = 0;
										startTime = xTaskGetTickCount();
                } else {
                    chassisData->functionFlag.autoGyroFlag = 1;
                }
            }
    } else {
				chassisData->functionFlag.autoGyroFlag = 0;
        startTime                              = xTaskGetTickCount(); // 非受伤状态，持续更新起始时间
    }
	
	startTime = startTime; // 消除警告
}
/*
------------------------------------------------------------------------------------------------------------------------
 */
/**
 *@brief 底盘模式切换
 *
 * @param updateData
 * @return int8_t
 */
static void chassis_update_remote_modeEvent(chassis_Data_t* chassisData) {

#if REMOTE == DR16_EN
    const uint8_t* const p_remote_PoleMode         = &remote_handler.remote_UseData.DR16.rc.PoleRight;
    const RemotePole_e remote_PoleAction_zoreForce = RemotePole_DOWN;
    const RemotePole_e remote_PoleAction_imu       = RemotePole_MID;
    const RemotePole_e remote_PoleAction_pc        = RemotePole_UP;
    const KeyList_e gryoDialKey                    = DialWheel_Up;
    const KeyAction_e gryoDialKeyAction            = KeyAction_SWITCH;
	    const KeyAction_e gryoDialKeyAction_switch               = KeyAction_SWITCH;
#else
    // 新遥控器
    const uint8_t* const p_remote_PoleMode             = &remote_handler.remote_UseData.ImgTmnLinkData.gear;
    const ImgTmmLinkPole_e remote_PoleAction_zoreForce = RemotePole_Left;
    const KeyList_e gryoDialKey                        = KEY_PAUSE;
    const KeyAction_e gryoDialKeyAction_switch               = KeyAction_SWITCH;
#endif
	
    const KeyList_e gryoKey         = KEY_SHIFT;
    const KeyAction_e gyrokeyAction_press = KeyAction_PRESS;
	
    if (remote_handler.pf_getPoleAction(*p_remote_PoleMode, remote_PoleAction_zoreForce)) {
			
      chassisData->chassis_controlData.chassisState.moveMode   = CHASSIS_ZERO_FORCE; // 右下停止
		chassisData->chassis_controlData.pcCmd.vx = 0;
		chassisData->chassis_controlData.pcCmd.vy = 0;
		chassisData->chassis_controlData.pcCmd.wz = 0;

        remote_handler.pf_cleanAllKeyMouseAction();
    } else {
        if (remote_handler.pf_getKeyMouseAction(gryoKey, gyrokeyAction_press) ||
            remote_handler.pf_getKeyMouseAction(gryoDialKey, gryoDialKeyAction_switch)) // 小陀螺
        {
            chassisData->chassis_controlData.chassisState.moveMode   = CHASSIS_GYRO;
					
			
        }else	if (remote_handler.pf_getPoleAction(*p_remote_PoleMode, remote_PoleAction_pc)) {
			
			chassisData->chassis_controlData.chassisState.moveMode   = CHASSIS_NO_FOLLOW_YAW; 
			
			
		} else if (can_handler.gimbalFlag.pcState > 1) 
				{
						chassisData->chassis_controlData.chassisState.moveMode   = CHASSIS_NO_FOLLOW_YAW; 
				}
				else {
#if CHASSIS == RUDDER_CHASSIS
					if(can_handler.gimbalFlag.turnFlag == 0){
						chassisData->chassis_controlData.chassisState.moveMode   = CHASSIS_FOLLOW_YAW; 
						
					}else{
						chassisData->chassis_controlData.chassisState.moveMode   = CHASSIS_NO_FOLLOW_YAW;
						
					}
#else 
				chassisData->chassis_controlData.chassisState.moveMode   = CHASSIS_FOLLOW_YAW; 
#endif
        }

        if (chassisData->functionFlag.adjustSwitch.autoGyroSwitch == 1 &&
            chassisData->chassis_controlData.chassisState.movePose == CHASSIS_FAIL &&
            chassisData->functionFlag.capFlag.capSuperFlag == 0) {
            autoGyroUnderAttack(chassisData); // 受伤状态下小陀螺自动开启
        }
    } 		
}

/*
------------------------------------------------------------------------------------------------------------------------
 */

/**
 *@brief 底盘移动标志位
 *
 * @param updateData
 * @return int8_t
 */
static void chassis_update_remote_moveFlag(control_remoteData_t* remoteData,chassis_Data_t* chassisData) {
#if REMOTE == DR16_EN
    const int16_t* forwardBackValue = &remote_handler.remote_UseData.DR16.rc.RightY;
    const int16_t* rightLeftValue   = &remote_handler.remote_UseData.DR16.rc.RightX;
#else
    const int16_t* forwardBackValue = &remote_handler.remote_UseData.ImgTmnLinkData.ctrlStickVrtR;
    const int16_t* rightLeftValue   = &remote_handler.remote_UseData.ImgTmnLinkData.ctrlStickHrznR;
#endif

    const KeyList_e forwardKey         = KEY_W;
    const KeyAction_e forwardKeyAction = KeyAction_PRESS;
    const KeyList_e backKey            = KEY_S;
    const KeyAction_e backAction       = KeyAction_PRESS;
    const KeyList_e leftKey            = KEY_A;
    const KeyAction_e leftKeyAction    = KeyAction_PRESS;
    const KeyList_e rightKey           = KEY_D;
    const KeyAction_e rightKeyAction   = KeyAction_PRESS;

    if (remote_handler.pf_getKeyMouseAction(forwardKey, forwardKeyAction) || (*forwardBackValue > RC_FORWARDBACK_VALUE)) {
        remoteData->moveForwaordBackFlag = 1;
    }

    else if (remote_handler.pf_getKeyMouseAction(backKey, backAction) || (*forwardBackValue < -RC_FORWARDBACK_VALUE)) {
        remoteData->moveForwaordBackFlag = -1;

    } else {
        remoteData->moveForwaordBackFlag = 0;
    }

    if (remote_handler.pf_getKeyMouseAction(leftKey, leftKeyAction) || *rightLeftValue < -RC_RIGHTLEFT_VALUE) {
        remoteData->moveRightLeftFlag = -1;
    }

    else if (remote_handler.pf_getKeyMouseAction(rightKey, rightKeyAction) || *rightLeftValue > RC_RIGHTLEFT_VALUE) {
        remoteData->moveRightLeftFlag = 1;
    }

    else {
        remoteData->moveRightLeftFlag = 0;
    }

    if (chassisData->chassis_controlData.chassisState.moveMode  == CHASSIS_GYRO) {
        remoteData->moveGyroFlag = 1;
    } else {
        remoteData->moveGyroFlag = 0;
    }
}

/*
------------------------------------------------------------------------------------------------------------------------
 */
/**
 *@brief 遥控数据更新
 *
 * @param updateData
 * @return int8_t
 */
static void chassis_update_remote_moveValue(control_remoteData_t* remoteData) {
#if REMOTE == DR16_EN
    const int16_t* p_remoteVXValue = &remote_handler.remote_UseData.DR16.rc.RightY;
    const int16_t* p_remoteVYValue = &remote_handler.remote_UseData.DR16.rc.RightX;
    const int16_t* p_remoteWZValue = &remote_handler.remote_UseData.DR16.rc.LeftX;

#else
    const int16_t* p_remoteVXValue = &remote_handler.remote_UseData.ImgTmnLinkData.ctrlStickVrtR;
    const int16_t* p_remoteVYValue = &remote_handler.remote_UseData.ImgTmnLinkData.ctrlStickHrznR;
    const int16_t* p_remoteWZValue = &remote_handler.remote_UseData.ImgTmnLinkData.ctrlStickHrznL;
#endif

    remoteData->VXValue = *p_remoteVXValue * CHASSIS_RC_VX_RATIO;
    remoteData->VYValue = *p_remoteVYValue * CHASSIS_RC_VY_RATIO;
    remoteData->WZValue = *p_remoteWZValue * CHASSIS_RC_WZ_RATIO;
}
/*********************************遥控器更新*************************************/
/*左手大拇指指向z轴方向，其余四指由x轴握向y轴方向，如果成功，那么判定为左手系。
左手坐标系中：从旋转轴的上方看下，顺时针方向为旋转正方向
绕z轴旋转	由x轴指向y轴的方向为正方向
绕x轴旋转	由y轴指向z轴的方向为正方向
绕y轴旋转	由z轴指向x轴的方向为正方向
*/
#if CHASSIS != RUDDER_CHASSIS
/**
 *@brief 底盘电机数据更新
 *
 * @param updateData
 */
/*
------------------------------------------------------------------------------------------------------------------------
 */
static void omni_update_motors(control_motorData_t* motorData) {

    for (uint8_t i = 0; i < 4; i++) {
        motorData->DriveRealSpeed[i] = can_handler.g_M3508s[omniOrder_arry[i]].speedRadianS;
    }
    motorData->YawRealAngle =
        rad_format(((float)can_handler.g_M6020s[4].ecd - (float)motorData->YawOffsetEcd) * MOTOR_YAW_ECD_TO_RAD);
    motorData->YawRealSpeed = can_handler.g_M6020s[4].speedRadianS;
}
/*
------------------------------------------------------------------------------------------------------------------------
 */
static void omni_update_imu(control_imuData_t* imuData,uint32_t YawOffsetEcd) {
    imuData->Angle_Y = -imu_handler.imuData.Pitch_Angle;
    imuData->Speed_Z = -imu_handler.imuData.Yaw_Speed / 2.0f / PI;
    imuData->Angle_X = imu_handler.imuData.Roll_Angle;
}

#else
/**
 *@brief 底盘电机数据更新
 *
 * @param updateData
 轮电机的正方向：
                                                           /|\
                          ----------|-----------
                         |					|						|
                         |	 | 			|      /|\	|
                         |	 |		  |				|		|
                         |  \|/		 	|				|		|
                         |			 		|			  		|	   \
        ----------------------------------
                         |					|				  	|	   /
                         |					|						|
                         |	 |			|			 /|\	|
                         |	 |			|				|		|
                         |	\|/			|				|		|
                   |__________|___________|
                                                                        |
                                                                        |

轮电机的方向：顺时针为正
                 \
         ⚪ |
                  |
                |/_



*/
/*
------------------------------------------------------------------------------------------------------------------------
 */
static void rudder_update_motors(control_motorData_t* motorData) {
    // 基于实际舵步前进赋值: 前右为0，前左为1，后左为2，后右为3;
    float rudderRealAngle[4];
    uint8_t rudderOrder;
	  uint16_t RudderOffsetEcd[4] = {MOTOR_RUDDER_OFFSET_ECD_1, MOTOR_RUDDER_OFFSET_ECD_2 ,MOTOR_RUDDER_OFFSET_ECD_3,MOTOR_RUDDER_OFFSET_ECD_4};
    for (uint8_t i = 0; i < 4; i++) {
       
			if(motorData->YawOffsetEcd == G_MOTOR_YAW_OFFSET_ECD){
				  rudderOrder          = rudderOrder_arry[i];
        motorData->DriveRealSpeed[i] = can_handler.g_M3508s[rudderOrder].speedRadianS;

			}else{
				  rudderOrder          = rudderOrder_arry_back[i];
				motorData->DriveRealSpeed[i] = can_handler.g_M3508s[rudderOrder].speedRadianS;
			}
							
		   motorData->RudderOffsetEcd[i] = RudderOffsetEcd[rudderOrder];
        rudderRealAngle[i]           = MOTOR_RUDDER_ECD_TO_RAD *
                             ((float)can_handler.g_M6020s[rudderOrder].ecd - (float)motorData->RudderOffsetEcd[i]);
        motorData->RudderRealAngle[i] = rad_format(rudderRealAngle[i]);
        motorData->RudderRealSpeed[i] = can_handler.g_M6020s[rudderOrder].speedRadianS; // 实际与正方向相反
    }
		
    float YawRealAngle = ((float)can_handler.g_M6020s[4].ecd - (float)motorData->YawOffsetEcd) * MOTOR_YAW_ECD_TO_RAD;
    motorData->YawRealAngle = rad_format(YawRealAngle);
    motorData->YawRealSpeed = can_handler.g_M6020s[4].speedRadianS;
}

static void rudder_update_imu(control_imuData_t* imuData,uint32_t YawOffsetEcd) {
	   if(YawOffsetEcd == G_MOTOR_YAW_OFFSET_ECD){
         imuData->Angle_Y = -imu_handler.imuData.Roll_Angle;
			}else{
				imuData->Angle_Y = imu_handler.imuData.Roll_Angle;
			}
			
    imuData->Speed_Z = -imu_handler.imuData.Yaw_Speed / 2.0f / PI;
    imuData->Angle_X = imu_handler.imuData.Pitch_Angle;
}

#endif
/**********************************************************************/
/*
------------------------------------------------------------------------------------------------------------------------
 */
/**
 *@brief 底盘全部数据更新
 *
 * @param updateData
 */
void chassis_update_data(chassis_Data_t* chassisData) {
	
    chassis_update_remote_modeEvent(chassisData);
    chassis_update_remote_moveFlag(&chassisData->chassis_controlData.control_remoteData,chassisData);
    chassis_update_remote_moveValue(&chassisData->chassis_controlData.control_remoteData);
	
	chassisData->chassis_controlData.pcCmd.vx = can_handler.pcCmd.vx;
	chassisData->chassis_controlData.pcCmd.vy = can_handler.pcCmd.vy;
	chassisData->chassis_controlData.pcCmd.wz = can_handler.pcCmd.wz;
	
#if CHASSIS != RUDDER_CHASSIS
    omni_update_motors(&chassisData->chassis_controlData.control_motorData);
    omni_update_imu(&chassisData->chassis_controlData.control_imuData,chassisData->chassis_controlData.control_motorData.YawOffsetEcd);
#else
		KeyList_e remote_key_X                      = KEY_X;
    KeyAction_e remote_keyAction_SWITCH         = KeyAction_SWITCH;
	if(remote_handler.pf_getKeyMouseAction(remote_key_X, remote_keyAction_SWITCH)){
				chassisData->chassis_controlData.control_motorData.YawOffsetEcd = G_MOTOR_YAW_OFFSET_ECD_BACK;
		}else{
				chassisData->chassis_controlData.control_motorData.YawOffsetEcd = G_MOTOR_YAW_OFFSET_ECD;
		}
    rudder_update_motors(&chassisData->chassis_controlData.control_motorData);
    rudder_update_imu(&chassisData->chassis_controlData.control_imuData,chassisData->chassis_controlData.control_motorData.YawOffsetEcd);
#endif
}

/*
------------------------------------------------------------------------------------------------------------------------
 */
/********************************标志位更新**************************************/

/**
 *@brief 底盘移动标志位更新
 *
 * @param chassisData
 */
void chassis_assaultFlag_update(chassis_Data_t* chassisData) {
    static float TriggerTime_last = 0;
    if (chassisData->chassis_controlData.control_remoteData.moveForwaordBackFlag == 1 &&
        chassisData->functionFlag.adjustSwitch.assaultSwitch == 1) {
        // 前进
        float TriggerTime = xTaskGetTickCount();
        if (TriggerTime_last == 0) {
            TriggerTime_last = TriggerTime;
        }
        if (TriggerTime - TriggerTime_last > 2000) {
            chassisData->functionFlag.assaultFlag = 1;
        }
    } else {
        TriggerTime_last                      = 0;
        chassisData->functionFlag.assaultFlag = 0;
    }
}

/*
------------------------------------------------------------------------------------------------------------------------
 */

/**
 *@brief 电容标志位更新
 *
 * @param chassisData
 */
void chassis_capFlag_update(chassis_Data_t* chassisData) {
    KeyList_e cap_key_C             = KEY_C;
    KeyList_e cap_key_E             = KEY_E;
    KeyList_e cap_key_G             = KEY_G;

    KeyList_e cap_dailWheel_dowm = DialWheel_Down;

    KeyList_e cap_KeyRev = KEY_REV;

    KeyAction_e cap_keyAction_switch    = KeyAction_SWITCH;
    KeyAction_e cap_keyAction_longPress = KeyAction_LONG_PRESS;;
 
    static const float* const p_cap_voltage = &cap_handler.cap_rxMess.voltage;
    functionFlag_t* const functionFlag      = &chassisData->functionFlag;

    if (functionFlag->adjustFlag.capEnOpenFlag == 1 || referee_handler.RXMessage.robot_status.mains_power_chassis_output == 1) {
        if (functionFlag->capFlag.capEnFlag == 1) {
            if (remote_handler.pf_getKeyMouseAction(cap_key_E, cap_keyAction_longPress)) {
                functionFlag->capFlag.capEnFlag = 0;
                // 长按无法修改开关的值
                remote_handler.pf_setKeyMouseAction(cap_key_E, KeyAction_SWITCH); // 设置开关为正
            }
        } else {
            if (remote_handler.pf_getKeyMouseAction(cap_key_E, KeyAction_SWITCH) == 0) {
                // 为了使重启更快，选择开关开启
                functionFlag->capFlag.capEnFlag = 1; // 打开电容(开关默认为零)
            }
        }
    } else {
        functionFlag->capFlag.capEnFlag = 0;
    }

    if (functionFlag->capFlag.capEnFlag == 1) {
        if (functionFlag->adjustFlag.capSuperOpenFlag == 0) {
            if (remote_handler.pf_getKeyMouseAction(cap_key_G, KeyAction_SWITCH) && *p_cap_voltage > 15 ) {
                functionFlag->capFlag.capSuperFlag = 1; // 开启飞坡标志位
            } else {
                functionFlag->capFlag.capSuperFlag = 0;
                if (*p_cap_voltage < 15) {
                    remote_handler.pf_cleanKeyMouseAction(cap_key_G, KeyAction_SWITCH);
                }
            }
        } else {
            functionFlag->capFlag.capSuperFlag = 1;
        }
        if (functionFlag->adjustFlag.capUseOpenFlag == 0) {
            if (remote_handler.pf_getKeyMouseAction(cap_dailWheel_dowm, cap_keyAction_switch) ||
                remote_handler.pf_getKeyMouseAction(cap_KeyRev, cap_keyAction_switch) ||
                functionFlag->capFlag.capSuperFlag == 1) {
                // 遥控器拨码开启电容，超级电容模式自动开启电容
                functionFlag->capFlag.capUseFlag = 1;
            }else if (remote_handler.pf_getKeyMouseAction(cap_key_C, cap_keyAction_switch)) {
                functionFlag->capFlag.capUseFlag = 1;
                remote_handler.pf_cleanKeyMouseAction(cap_dailWheel_dowm,
                                                      cap_keyAction_switch); // 操作键盘，清除遥控器标志位
                remote_handler.pf_cleanKeyMouseAction(cap_KeyRev,
                                                      cap_keyAction_switch); // 操作键盘，清除遥控器标志位
            }else if (chassisHandler.chassisData.chassis_controlData.chassisState.movePose  == CHASSIS_SLOPE_UP) {
                functionFlag->capFlag.capUseFlag = 1;
            }else {
                functionFlag->capFlag.capUseFlag = 0;
            }
        } else {
            functionFlag->capFlag.capUseFlag = 1;
        }
    }
}
/*
------------------------------------------------------------------------------------------------------------------------
 */

/**
 *@brief 受伤标志位更新
 *
 * @param chassisData
 */
void chassis_woundedFlag_update(chassis_Data_t* chassisData) {
    static float TriggerTime_last = 0;
    static hurt_data_t* hurt_data = &referee_handler.RXMessage.hurt_data;

    static const __packed uint16_t* const current_HP = &referee_handler.RXMessage.robot_status.current_HP;
    static float last_current_HP                     = 0;
    if (chassisData->functionFlag.adjustSwitch.woundedSwitch == 1) {
        float TriggerTime = xTaskGetTickCount();

        if (hurt_data->HP_deduction_reason == 0 && last_current_HP - *current_HP >= 10) {
            TriggerTime_last = TriggerTime; // 更新最后一次受击打时间

            chassisData->functionFlag.woundedFlag = 1;
        }
        if (TriggerTime - TriggerTime_last > 5000.0f) {
            chassisData->functionFlag.woundedFlag = 0;
        }
        last_current_HP = *current_HP;
    }
    if (chassisData->functionFlag.adjustFlag.woundedEnFlag == 1) {
        // 强制为1
        chassisData->functionFlag.woundedFlag = 1;
    }
}
/*
------------------------------------------------------------------------------------------------------------------------
 */
/**
 *@brief 功率标志位更新
 *
 * @param chassisData
 */
void chassis_powerUseFlag_update(chassis_Data_t* chassisData) {
    static const uint8_t* const cap_lowVFlag    = &cap_handler.cap_rxMess.lowVFlag;
    static const uint8_t* const cap_highVFlag   = &cap_handler.cap_rxMess.highVFlag;
    static const uint8_t* const cap_errorFlag   = &cap_handler.cap_rxMess.errorFlag;
    static const float* const cap_voltage       = &cap_handler.cap_rxMess.voltage;
    static const uint8_t* const cap_offLineFlag = &cap_handler.cap_check.OffLineFlag;
    uint8_t cap_enFlag                          = chassisData->functionFlag.capFlag.capEnFlag;
    uint8_t cap_useFlag                         = chassisData->functionFlag.capFlag.capUseFlag;
		static float cap_use_voltage =8.5f;
	
	if(*cap_voltage < 8.5f){
			cap_use_voltage = 14.0f;
	}else if(*cap_voltage > 14.0f){
			cap_use_voltage = 8.5f;
	}
    if (*cap_lowVFlag == 2 || *cap_highVFlag == 1 || cap_enFlag == 0 || *cap_errorFlag == 1 || *cap_voltage < cap_use_voltage||
        cap_useFlag == 0 || *cap_offLineFlag == 1) {
					if(*cap_voltage > 8.5f &&  chassisData->chassis_controlData.chassisState.movePose == CHASSIS_SLOPE_UP){
						chassisData->functionFlag.powerUseFlag = 1;
					}else{
						chassisData->functionFlag.powerUseFlag = 0;
					}
        
    } else {
						chassisData->functionFlag.powerUseFlag = 1;
    }
}
/*
------------------------------------------------------------------------------------------------------------------------
 */

/**
 *@brief 底盘标志位更新
 *
 * @param chassisData
 */
void chassis_FunctionFlag_update(chassis_Data_t* chassisData) {
    /* 袭击标志位 */
    chassis_assaultFlag_update(chassisData);
    /* 电容标志为 */
    chassis_capFlag_update(chassisData);
    /* 受伤标志位 */
    chassis_woundedFlag_update(chassisData);
    /* 功率标志位 */
    chassis_powerUseFlag_update(chassisData);
}
/**********************************************************************/
#if CHASSIS == OMNI_CHASSIS_NEO
float omni_targetSpeed_set(chassis_Data_t* chassisData) {

    float TargetSpeed      = 0;
    PowerControl_t* PowerControl = &chassisData->chassis_controlData.controlData.PowerControl;
    if (PowerControl->PowerRamp.PowerRamp_Limit < 60) {
        TargetSpeed = 0.03f * (PowerControl->PowerRamp.PowerRamp_Limit) + 1.0f;
    } else if (PowerControl->PowerRamp.PowerRamp_Limit < 120) {
        if (chassisData->functionFlag.assaultFlag != 1 || chassisData->functionFlag.woundedFlag != 1) {
            TargetSpeed = 3.0f; // 3.0
        } else {
            // 受击打或者冲锋模式下提高前进速度
            TargetSpeed = 4.0f; // 4.0
        }
    } else {
        // 开电容的情况下
        if (chassisData->functionFlag.assaultFlag != 1 || chassisData->functionFlag.woundedFlag != 1) {
            TargetSpeed = 4.0f;
        } else {
            // 受击打或者冲锋模式下提高前进速度
            TargetSpeed = 5.0f;
        }
        if (chassisData->functionFlag.capFlag.capSuperFlag == 1) {
            // 开启飞坡模式
            TargetSpeed = 6.0f;
        }
    }

    return TargetSpeed;
}
/*
------------------------------------------------------------------------------------------------------------------------
 */

uint32_t omni_powerGryo_set(uint32_t MAXpower, float realWZ, float TrightWZ, float minWZ) {

    uint32_t randomSpeed      = 0;
    static uint32_t UserPower = 0;
    static float TriggerTime  = 0;
    static float dynamicSpeed = 0;
    if (xTaskGetTickCount() - TriggerTime > 1000.0f) {	
        bspRNGHandlerGetRangeRandom((minWZ * 100.0f), (TrightWZ * 100.0f), &randomSpeed);
        TriggerTime  = xTaskGetTickCount();
        dynamicSpeed = (float)randomSpeed / 100;
    }
    if (realWZ < minWZ) {
        UserPower = MAXpower;
    } else if (realWZ > dynamicSpeed) {
        UserPower = 0;
    }
    return UserPower;
}

/*
------------------------------------------------------------------------------------------------------------------------
 */
static uint16_t omni_getMaxPower(chassis_Data_t* chassisData) {
    uint32_t UserPower                                 = 0;
    static const __packed uint16_t* const power_limit  = &referee_handler.RXMessage.robot_status.chassis_power_limit;

    chassisState_t* chassisState = &chassisData->chassis_controlData.chassisState;
    functionFlag_t* functionFlag = &chassisData->functionFlag;
    controlData_t* controlData   = &chassisData->chassis_controlData.controlData;

    /*功率模式*/
    if (chassisData->functionFlag.powerUseFlag == 0) {
        // 没电容
        if (chassisState->moveMode == CHASSIS_GYRO) {
            // 小陀螺模式
            if (chassisState->moveState == CHASSIS_GYRO_STOP && chassisState->moveFrontBack == MOVE_STOP &&
                chassisState->moveRightLeft == MOVE_STOP) {
                // 小陀螺模式不走
                controlData->speedControl_WZ.target_Limit = 2.5f;
                if (functionFlag->woundedFlag == 0) {
                    /*不受击打模式*/
                    UserPower = int16_constrain(*power_limit * 0.9f, 0, 60); //>1.8r/s
                } else {
                    /*受击打模式*/
                    if (chassisData->functionFlag.adjustSwitch.dynamicGyroSwtich == 1) {
                        UserPower =
                            omni_powerGryo_set(*power_limit, chassisData->chassis_controlData.control_imuData.Speed_Z,
                                               2.5f, 1.5f);
                    } else {
                        UserPower = int16_constrain(*power_limit * 0.9f, 0, 100);
                    }
                }
            } else // 小陀螺模式走
            {
                if (functionFlag->woundedFlag == 1 && functionFlag->assaultFlag == 0) {
                    // 受击打并且没有冲锋模式

                    // 小陀螺转速高，平移速度降低
                    UserPower                                 = *power_limit;
                    controlData->speedControl_WZ.target_Limit = controlData->speedControl_VX.target_Limit * 0.7f;

                } else {
                    // 小陀螺转速低，平移速度高
                    UserPower                                 = *power_limit;
                    controlData->speedControl_WZ.target_Limit = controlData->speedControl_VX.target_Limit * 0.2f;
                }
            }
        } else {
            // 不陀螺模式
            if (functionFlag->woundedFlag == 0 && functionFlag->assaultFlag == 0 &&
                chassisState->movePose != CHASSIS_SLOPE_UP) {
                UserPower = int16_constrain(*power_limit, 0, 100);
            } else {
                // 受擊打或者冲锋或者上坡
                UserPower = *power_limit;
            }
        }
    } else {
        // 有电容
        if (chassisState->moveMode == CHASSIS_GYRO) {
            // 小陀螺模式
            controlData->speedControl_WZ.target_Limit = 3.5f;
            if (chassisState->moveState == CHASSIS_GYRO_STOP && chassisState->moveFrontBack == MOVE_STOP &&
                chassisState->moveRightLeft == MOVE_STOP) {
                if (functionFlag->woundedFlag == 0) {
                    /*不受击打模式*/
                    UserPower = int16_constrain(*power_limit * 0.9f, 0, 60);
                } else {
                    if (chassisData->functionFlag.adjustSwitch.dynamicGyroSwtich == 1) {
                        UserPower = omni_powerGryo_set(int16_constrain(*power_limit + 40,0,120),
                                                       chassisData->chassis_controlData.control_imuData.Speed_Z,
                                                       3.0f, 1.5f);
                    } else {
                        UserPower = int16_constrain(*power_limit + CAP_PROVIDE_MAX,0,120);
                    }
                }
            } else {
                if (functionFlag->woundedFlag == 1 && functionFlag->assaultFlag == 0) {
                    // 小陀螺转速高，平移速度降低
                    UserPower        = int16_constrain(*power_limit + 30,0,120);
                    controlData->speedControl_WZ.target_Limit = controlData->speedControl_VX.target_Limit * 0.7f;
                } else {
                    // 小陀螺转速低，平移速度高
                    UserPower        = int16_constrain(*power_limit + 30,0,120);
                    controlData->speedControl_WZ.target_Limit = controlData->speedControl_VX.target_Limit * 0.2f;
                }
            }
        } else {
            // 直行
            if (functionFlag->capFlag.capSuperFlag == 1) {
                 UserPower  = int16_constrain(*power_limit + 150, 0,300);
            }else if(chassisState->movePose == CHASSIS_SLOPE_UP){
							//上坡
					    	 UserPower = int16_constrain(*power_limit + 150, 0,300);
						}else if (functionFlag->woundedFlag == 1) {
							//受击打
                UserPower = int16_constrain(*power_limit + 60, 0, 130);
            }else if(functionFlag->assaultFlag == 1){ 
							//冲锋模式
								UserPower = int16_constrain(*power_limit + 60, 0, 130);
						}
						else {
                // 普通模式
                UserPower = int16_constrain(*power_limit + 40, 0, 120);
            }
        }
    }

	return UserPower;
}
#else
/*
------------------------------------------------------------------------------------------------------------------------
 */


/**
 *@brief 舵轮目标速度设置
 *
 * @param chassisData
 * @return float
 */
float rudder_targetSpeed_set(chassis_Data_t* chassisData) {

       float TargetSpeed      = 0;
    PowerControl_t* PowerControl = &chassisData->chassis_controlData.controlData.PowerControl;
    if (PowerControl->PowerRamp.PowerRamp_Limit < 60) {
        TargetSpeed = 0.04f * (PowerControl->PowerRamp.PowerRamp_Limit) + 1.0f;
    } else if (PowerControl->PowerRamp.PowerRamp_Limit < 120) {
        if (chassisData->functionFlag.assaultFlag != 1 || chassisData->functionFlag.woundedFlag != 1) {
            TargetSpeed = 3.5f; // 3.5
        } else {
            // 受击打或者冲锋模式下提高前进速度
            TargetSpeed = 4.5f; // 4.0
        }
    } else {
        // 开电容的情况下
        if (chassisData->functionFlag.assaultFlag != 1 || chassisData->functionFlag.woundedFlag != 1) {
            TargetSpeed = 4.5f;
        } else {
            // 受击打或者冲锋模式下提高前进速度
            TargetSpeed = 5.5f;
        }
        if (chassisData->functionFlag.capFlag.capSuperFlag == 1) {
            // 开启飞坡模式
            TargetSpeed = 6.5f;
        }
    }
		//调整小陀螺移动卡轮子
    if (chassisData->chassis_controlData.chassisState.moveMode == CHASSIS_GYRO) {
        chassisData->chassis_controlData.controlData.speedControl_VX.reduceSpeedEnFlag = 1;
        chassisData->chassis_controlData.controlData.speedControl_VX.addSpeedEnFlag    = 1;
        chassisData->chassis_controlData.controlData.speedControl_VX.target_add        = 5.0f;
        chassisData->chassis_controlData.controlData.speedControl_VX.target_reduce     = 20.0f;
    } else {
        chassisData->chassis_controlData.controlData.speedControl_VX.reduceSpeedEnFlag = 0;
        chassisData->chassis_controlData.controlData.speedControl_VX.addSpeedEnFlag    = 0;
    }
	
    return TargetSpeed;
}
/*
------------------------------------------------------------------------------------------------------------------------
 */


/**
 *@brief 舵轮小陀螺功率设置
 *
 * @param MAXpower
 * @param realWZ
 * @param TrightWZ
 * @param minWZ
 * @return uint32_t
 */

float debugRandomSpeed;
uint32_t rudder_powerGryo_set(uint32_t MAXpower, float realWZ, float TrightWZ, float minWZ) {
    static float lastTriggerTime = 0;
    uint32_t randomSpeed         = 0;
    static uint32_t UserPower    = 0;
    float TriggerTime            = xTaskGetTickCount();
    static float dynamicSpeed;
    if (TriggerTime - lastTriggerTime > 1000.0f) {
        bspRNGHandlerGetRangeRandom((minWZ * 100.0f), (TrightWZ * 100.0f), &randomSpeed);
        lastTriggerTime = TriggerTime;
        dynamicSpeed    = (float)randomSpeed / 100;
    }
    if (realWZ < minWZ) {
        UserPower = MAXpower;
    } else if (realWZ > dynamicSpeed) {
        UserPower = 0;
    }
    return UserPower;
}

/*
------------------------------------------------------------------------------------------------------------------------
 */
/**
 *@brief 舵轮功率设置
 *
 * @param chassisData
 */
static uint16_t rudder_getMaxPower(chassis_Data_t* chassisData) {
    uint16_t UserPower= 0;
    static const __packed uint16_t* const power_limit  = &referee_handler.RXMessage.robot_status.chassis_power_limit;

    chassisState_t* chassisState = &chassisData->chassis_controlData.chassisState;
    functionFlag_t* functionFlag = &chassisData->functionFlag;
    controlData_t* controlData   = &chassisData->chassis_controlData.controlData;


    /*功率模式*/
    if (chassisData->functionFlag.powerUseFlag == 0) {
        // 没电容
        if (chassisState->moveMode == CHASSIS_GYRO) {
            // 小陀螺模式
            if (chassisState->moveState == CHASSIS_GYRO_STOP && chassisState->moveFrontBack == MOVE_STOP &&
                chassisState->moveRightLeft == MOVE_STOP) {
                // 小陀螺模式不走
                controlData->speedControl_WZ.target_Limit = 3.0f;
                if (functionFlag->woundedFlag == 0) {
                    /*不受击打模式*/
                    UserPower = int16_constrain(*power_limit * 0.9f, 0, 60); //>1.8r/s
                }else {
                    /*受击打模式*/
                    if (chassisData->functionFlag.adjustSwitch.dynamicGyroSwtich == 1) {
                        UserPower =
                            rudder_powerGryo_set(*power_limit, chassisData->chassis_controlData.control_imuData.Speed_Z,
                                                 2.0f, 1.5f);
                    } else {
                        UserPower = *power_limit;
                    }
                }
            } else // 小陀螺模式走
            {
                if (functionFlag->woundedFlag == 1 && functionFlag->assaultFlag == 0) {
                    // 受击打并且没有冲锋模式

                    // 小陀螺转速高，平移速度降低
                    UserPower                                 = *power_limit;
                    controlData->speedControl_WZ.target_Limit = controlData->speedControl_VX.target_Limit * 0.8f;

                } else {
                    // 小陀螺转速低，平移速度高
                    UserPower                                 =  int16_constrain(*power_limit, 0, 100); 
                    controlData->speedControl_WZ.target_Limit = controlData->speedControl_VX.target_Limit * 0.3f;
                }
            }
        } else {
            // 不陀螺模式
            if (functionFlag->woundedFlag == 0 && functionFlag->assaultFlag == 0 &&
                chassisState->movePose != CHASSIS_SLOPE_UP) {
									//普通模式
                UserPower = int16_constrain(*power_limit, 0, 100); // 80
            } else {
                // 受擊打或者冲锋或者上坡
                UserPower = *power_limit;
            }
        }
    } else {
        // 有电容
        if (chassisState->moveMode == CHASSIS_GYRO) {
            // 小陀螺模式
            controlData->speedControl_WZ.target_Limit = 3.5f;
            if (chassisState->moveState == CHASSIS_GYRO_STOP && chassisState->moveFrontBack == MOVE_STOP &&
                chassisState->moveRightLeft == MOVE_STOP) {
                if (functionFlag->woundedFlag == 0) {
                    /*不受击打模式*/
                    UserPower = int16_constrain(*power_limit * 0.9f, 0, 80); //>1.8r/s
                } else {
                    if (chassisData->functionFlag.adjustSwitch.dynamicGyroSwtich == 1) {
                        UserPower =
                            rudder_powerGryo_set(int16_constrain(*power_limit + 40, 0,130) ,
                                                 chassisData->chassis_controlData.control_imuData.Speed_Z ,
                                                 2.5f, 1.5f);
                    } else {
                        UserPower  = int16_constrain(*power_limit + CAP_PROVIDE_MAX, 0,120);
                    }
                }
            } else {
                if (functionFlag->woundedFlag == 1 && functionFlag->assaultFlag == 0) {
                    // 小陀螺转速高，平移速度降低
                    UserPower   =int16_constrain(*power_limit + 40, 0,120) ;
                    controlData->speedControl_WZ.target_Limit = controlData->speedControl_VX.target_Limit * 0.8f;
                } else {
                    // 小陀螺转速低，平移速度高
                   UserPower   =int16_constrain(*power_limit + 40, 0,120) ;
                   controlData->speedControl_WZ.target_Limit = controlData->speedControl_VX.target_Limit * 0.3f;
                }
            }
        } else {
            // 直行
            if (functionFlag->capFlag.capSuperFlag == 1) {
                 UserPower  = int16_constrain(*power_limit + CAP_FIY_MAX, 0,300);
            }else if(chassisState->movePose == CHASSIS_SLOPE_UP){
							//上坡
					    	 UserPower = *power_limit + 150;
						}else if (functionFlag->woundedFlag == 1) {
							//受击打
                UserPower = int16_constrain(*power_limit + 50, 0, 140);
            }else if(functionFlag->assaultFlag == 1){
							//冲锋模式
								UserPower = int16_constrain(*power_limit + 50, 0, 140);
						}
						else {
                // 普通模式
                UserPower = int16_constrain(*power_limit + 30, 0, 120);
            }
        }
    }
	return UserPower;
}
#endif

/*
------------------------------------------------------------------------------------------------------------------------
 */

/*
------------------------------------------------------------------------------------------------------------------------
 */
/**
 *@brief 底盘功率限制
 *
 * @param chassisData
 * @return float
 */
void chassis_powerLimit(chassis_Data_t* chassisData) {

    DJIMotors_measure_t* p_MotorDrive = can_handler.g_M3508s;
    controlData_t* controlData   = &chassisData->chassis_controlData.controlData;
    PowerControl_t* PowerControl = &chassisData->chassis_controlData.controlData.PowerControl;
	uint16_t UserPower = 0;
    int16_t motorDriveSpeed_rpm[4]  = {0};
    int16_t motorRudderSpeed_rpm[4] = {0};
    static const __packed uint16_t* const power_buffer = &referee_handler.RXMessage.power_heat_data.buffer_energy;
    if(cap_handler.cap_rxMess.capPower >= 0){
			//此时电容在充电
			PowerControl ->realPower_int = cap_handler.cap_rxMess.chassisPower;
		}else{
			//此时电容在放电
				PowerControl ->realPower_int = cap_handler.cap_rxMess.chassisPower - cap_handler.cap_rxMess.capPower;
		}
		
#if CHASSIS != RUDDER_CHASSIS
	 PowerControl->PowerRamp.PowerRamp_Limit = omni_getMaxPower(chassisData);
    for (uint8_t i = 0; i < 4; i++) {
        motorDriveSpeed_rpm[i] = p_MotorDrive[omniOrder_arry[i]].speed_rpm;
    }
		
    controlData->speedControl_VX.target_Limit = controlData->speedControl_VY.target_Limit =
        omni_targetSpeed_set(chassisData);
	
#else
	 PowerControl->PowerRamp.PowerRamp_Limit  = rudder_getMaxPower(chassisData);
    DJIMotors_measure_t* p_MotorRudder = can_handler.g_M6020s;
		uint8_t rudderOrder = 0;
    for (uint8_t i = 0; i < 4; i++) {
			if(chassisData->chassis_controlData.control_motorData.YawOffsetEcd == G_MOTOR_YAW_OFFSET_ECD){
			   rudderOrder = rudderOrder_arry[i];
			}else{
				rudderOrder = rudderOrder_arry_back[i];
			}
        motorDriveSpeed_rpm[i]  = p_MotorDrive[rudderOrder].speed_rpm;
        motorRudderSpeed_rpm[i] = p_MotorRudder[rudderOrder].speed_rpm;
    }
		
    controlData->speedControl_VX.target_Limit = controlData->speedControl_VY.target_Limit =
        rudder_targetSpeed_set(chassisData);
#endif

	
    if (*power_buffer < 40.0f) {
        UserPower = PowerControl->targetPower_out * (*power_buffer / 40.0f);
    }else{
			UserPower = PowerControl->targetPower_out;
	}
	
	
    if (referee_handler.RXMessage.robot_status.chassis_power_limit > 300.0f) {
        // 当裁判系统无线功率时候不进行功率控制
        chassisData->functionFlag.adjustSwitch.powerControlSwitch = 0;
    }
    if (chassisData->functionFlag.adjustSwitch.powerControlSwitch == 1) {
        float powerScaling = 0.0f;

        powerScaling = Power_Fun.power_control(
            chassisData->chassis_controlData.control_motorData.DriveOutCurrent, motorDriveSpeed_rpm,
            chassisData->chassis_controlData.control_motorData.RudderOutCurrent, motorRudderSpeed_rpm,
            UserPower);

        // 判断有无对功率做过限制
        if (powerScaling < 1.0f) {
            chassisData->chassis_controlData.chassisState.powerLimit = 1;
			// 下一时刻的输出有可能会超过功率限制值，需要对功率进行限制
			//飞坡，上坡需要功率的情况下
			chassisData->chassis_controlData.controlData.PowerControl.powerLoopSwitch = 1;
        } else {
            chassisData->chassis_controlData.chassisState.powerLimit = 0;
			chassisData->chassis_controlData.controlData.PowerControl.powerLoopSwitch = 0;
        }
    }
}

/*
------------------------------------------------------------------------------------------------------------------------
 */
/**********************************************************************/
/**
 * @brief 全向轮底盘电机设置电流
 */
void omni_motorSetCurrent(chassis_Data_t* chassisData) {
    control_motorData_t* control_motorData = &chassisData->chassis_controlData.control_motorData;
    bsp_can_handler_CAN1_setM3508sCurrent(control_motorData->DriveOutCurrent[2], control_motorData->DriveOutCurrent[3],
                                          control_motorData->DriveOutCurrent[0], control_motorData->DriveOutCurrent[1]);
}

/*
------------------------------------------------------------------------------------------------------------------------
 */

/**
 *@brief 舵轮底盘电机设置电流
 *
 * @param chassisData
 */
void rudder_motorSetCurrent(chassis_Data_t* chassisData) {
    control_motorData_t* control_motorData = &chassisData->chassis_controlData.control_motorData;

    int16_t DriveOutCurrent[4];
    int16_t RudderOutCurrent[4];
	uint8_t rudderOrder = 0;
	
    for (int i = 0; i < 4; i++) {
			if(chassisData->chassis_controlData.control_motorData.YawOffsetEcd == G_MOTOR_YAW_OFFSET_ECD){
			   rudderOrder = rudderOrder_arry[i];
				DriveOutCurrent[rudderOrder]  = control_motorData->DriveOutCurrent[i];
			}else{
				 rudderOrder = rudderOrder_arry_back[i];
				DriveOutCurrent[rudderOrder]  = control_motorData->DriveOutCurrent[i];
			}
        
        RudderOutCurrent[rudderOrder] = control_motorData->RudderOutCurrent[i];
    }
	
    bsp_can_handler_CAN1_setM3508sCurrent(DriveOutCurrent[0], DriveOutCurrent[1], DriveOutCurrent[2],
                                          DriveOutCurrent[3]);

    bsp_can_handler_CAN1_setM6020sCurrent(RudderOutCurrent[0], RudderOutCurrent[1], RudderOutCurrent[2],
                                          RudderOutCurrent[3]);
}

/*
------------------------------------------------------------------------------------------------------------------------
 */

/**
 *@brief 底盘在线检测
 *
 */
void bsp_chassis_handler_onlineCheck(void) {

    if (chassisHandler.chassis_check.InfoUpdateFrame < 1) {
        chassisHandler.chassis_check.OffLineFlag = 1; // 离线了
    }

    else {
        chassisHandler.chassis_check.OffLineFlag = 0; // 未离线
    }

    chassisHandler.chassis_check.InfoUpdateFrame = 0;
}
/*
------------------------------------------------------------------------------------------------------------------------
 */

/**
 * @brief 底盘标志位初始化
 *
 * @param functionFlag
 */
void chassis_Flag_Init(functionFlag_t* functionFlag) {
    functionFlag->adjustSwitch.powerControlSwitch = POWERCONTROL_SWITCH;
    functionFlag->adjustFlag.capEnOpenFlag        = CAP_EN_OPENFLAG;
    functionFlag->adjustFlag.capUseOpenFlag       = CAP_USE_OPENFLAG;
    functionFlag->adjustFlag.capSuperOpenFlag     = CAP_SUPER_OPENFLAG;
    functionFlag->adjustSwitch.assaultSwitch      = ASSAUL_SWITCH;
    functionFlag->adjustSwitch.woundedSwitch      = WOUNDED_SWITCH;
    functionFlag->adjustSwitch.autoGyroSwitch     = AUTOGYRO_SWITCH;
    functionFlag->adjustSwitch.dynamicGyroSwtich  = DYNAMICGRYO_SWITCH;
}

/*
------------------------------------------------------------------------------------------------------------------------
 */

int8_t chassis_handler_Init(void) {
    if (false != chassisHandler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */


    /* 2,Init  queue                            */


    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)chassisThread, "ChassisThreadhandle", CHASSIS_STK_SIZE_RX,
                              &chassisHandler, CHASSIS_TASK_PRIO_RX, &chassisHandler.chassisThreadHandle)) {
        return 0;
    }
    /* 5, Init                            */
    Power_Fun.power_init();

    chassis_control_init(&chassisHandler.chassisData.chassis_controlData);
    chassis_Flag_Init(&chassisHandler.chassisData.functionFlag);

    chassisHandler.initFlag = true;
    return 0;
}
