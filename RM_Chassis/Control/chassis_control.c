/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               chassis_control.c
** @author:             李文浩
** @date:               2025-04-21
** @version:            V1.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/



/************************************头文件*******************************************/
#include "chassis_control.h"
#include "bsp_imu_handler.h"
#include "QuaternionEKF.h"
#include "bsp_dwt.h"
/************************************宏定义*******************************************/



/***********************************数据声明******************************************/



/***********************************函数声明******************************************/



/***********************************全局变量******************************************/
float INS_vx,INS_vy;//使用滤波前的加速度进行积分得到的数据
float QEKF_INS_vx,QEKF_INS_vy;//使用滤波后的加速度进行积分得到的数据
float G_ax,G_ay,G_az;//滤波前数据相对于地面系的加速度
float QEKF_G_ax,QEKF_G_ay,QEKF_G_az;//滤波后数据相对于地面系的加速度
float Accel_I_time;//积分间隔时间
KalmanFilter_od_t KF_vx,KF_vy;

/***********************************函数定义******************************************/

// 只做单纯的控制，不与其他文件耦合

/*******************************用户数据定义************************************/

/***********************************接口赋值************************************/

/*******************************************************************************/
void speedRamp_init(speedControl_t* speedRampVX, speedControl_t* speedRampVY, speedControl_t* speedRampWZ) {
    speedRampVX->addSpeedEnFlag    = CHASSIS_VX_SPEED_ADD_EN;
    speedRampVX->reduceSpeedEnFlag = CHASSIS_VX_SPEED_RED_EN;
    speedRampVY->addSpeedEnFlag    = CHASSIS_VY_SPEED_ADD_EN;
    speedRampVY->reduceSpeedEnFlag = CHASSIS_VY_SPEED_RED_EN;
    speedRampWZ->addSpeedEnFlag    = CHASSIS_WZ_SPEED_ADD_EN;
    speedRampWZ->reduceSpeedEnFlag = CHASSIS_WZ_SPEED_RED_EN;

    speedRampVX->target_Limit  = CHASSIS_VX_SPEED_LIMIT;
    speedRampVX->target_add    = CHASSIS_VX_SPEED_ADD;
    speedRampVX->target_reduce = CHASSIS_VX_SPEED_REDUCE;
    speedRampVY->target_Limit  = CHASSIS_VY_SPEED_LIMIT;
    speedRampVY->target_add    = CHASSIS_VY_SPEED_ADD;
    speedRampVY->target_reduce = CHASSIS_VY_SPEED_REDUCE;
    speedRampWZ->target_Limit  = CHASSIS_WZ_SPEED_LIMIT;
    speedRampWZ->target_add    = CHASSIS_WZ_SPEED_ADD;
    speedRampWZ->target_reduce = CHASSIS_WZ_SPEED_REDUCE;

    ramp_init(&speedRampVX->Ramp, ((float)CHASSIS_TASK_DELAY_TIME / 1000.0f), CHASSIS_VX_SPEED_LIMIT,
              -CHASSIS_VX_SPEED_LIMIT);
    ramp_init(&speedRampVY->Ramp, ((float)CHASSIS_TASK_DELAY_TIME / 1000.0f), CHASSIS_VY_SPEED_LIMIT,
              -CHASSIS_VY_SPEED_LIMIT);
    ramp_init(&speedRampWZ->Ramp, ((float)CHASSIS_TASK_DELAY_TIME / 1000.0f), CHASSIS_WZ_SPEED_LIMIT,
              -CHASSIS_WZ_SPEED_LIMIT);
}

void powerRamp_init(PowerControl_t* PowerControl) {
	
    PowerControl->PowerRamp.powerRampEnFlag   = G_CHASSIS_POWER_EN;
    PowerControl->PowerRamp.PowerRamp_Limit = CHASSIS_POWER_LIMIT;
    PowerControl->PowerRamp.PowerRamp_add   = G_CHASSIS_POWER_ADD;
    PowerControl->PowerRamp.PowerRamp_start = CHASSIS_POWER_START;
    ramp_init(&PowerControl->PowerRamp.Ramp, ((float)CHASSIS_TASK_DELAY_TIME / 1000.0f), CHASSIS_POWER_LIMIT, 0);
}

void chassis_function_init(functionControl_t* functionControl) {
    functionControl->speedMatchSwitch         = SPEEDMATCHSWITCH;
    functionControl->gyroAngleFixSwitch       = GYROANGLEFIXSWITCH;
    functionControl->gravityfeedforwardSwitch = GRAVITYFEEDFORWARDSWITCH;
}

void chassis_KF_init(){
	
	kalmanFilterInit_od(&KF_vx,0,0.1,0.05,0.05,1,0.01);
	kalmanFilterInit_od(&KF_vy,0,0.1,0.05,0.05,1,0.01);
	
	return;
}

/**
 * @brief 底盘控制初始化
 *
 */
void chassis_control_init(chassis_controlData_t* chassis_controlData) {
    controlData_t* controlData = &chassis_controlData->controlData;
    for (uint8_t i = 0; i < 4; i++) {

        PID_Init(&controlData->motorDriveSpeedPID[i], MOTOR_DRIVE_SPEED_PID_MAX_OUT, MOTOR_DRIVE_SPEED_PID_MAX_IOUT,
                 0.0f, MOTOR_DRIVE_SPEED_PID_KP, MOTOR_DRIVE_SPEED_PID_KI, MOTOR_DRIVE_SPEED_PID_KD, 0.0f, 0.0f,
                 0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
        PID_Init(&controlData->motorRudderAnglePID[i], MOTOR_RUDDER_ANGLE_PID_MAX_OUT, MOTOR_RUDDER_ANGLE_PID_MAX_IOUT,
                 0.0f, MOTOR_RUDDER_ANGLE_PID_KP, MOTOR_RUDDER_ANGLE_PID_KI, MOTOR_RUDDER_ANGLE_PID_KD, 0.0f, 0.0f,
                 0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
        PID_Init(&controlData->motorRudderSpeedPID[i], MOTOR_RUDDER_SPEED_PID_MAX_OUT, MOTOR_RUDDER_SPEED_PID_MAX_IOUT,
                 0.0f, MOTOR_RUDDER_SPEED_PID_KP, MOTOR_RUDDER_SPEED_PID_KI, MOTOR_RUDDER_SPEED_PID_KD,0.0f, 0.0f,
                 0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
    }

    PID_Init(&controlData->chassisFollowAnglePID, CHASSIS_FOLLOW_ANGLE_PID_MAX_OUT, CHASSIS_FOLLOW_ANGLE_PID_MAX_IOUT,
             0.0f, CHASSIS_FOLLOW_ANGLE_PID_KP, CHASSIS_FOLLOW_ANGLE_PID_KI, CHASSIS_FOLLOW_ANGLE_PID_KD, 0.0f, 0.0f,
             0.00159154943091895335768883763373f, 0.0f, 4, 0x11);

    PID_Init(&controlData->chassisGyroAngleFixPID, 1.2f, 0.2f, 0, 1, 0.06f, 0, 0, 0,
             0.00159154943091895335768883763373f, 0, 4, 0x11);

    PID_Init(&controlData->PowerControl.powerLoopPID, 20, 20, 0, 0.0f, 0.8f, 0, 0, 0, 0.00159154943091895335768883763373f, 0.0f, 4,
             0x11);
    chassis_controlData->control_motorData.YawOffsetEcd = MOTOR_YAW_OFFSET_ECD; // 须与云台代码中设置的YAW轴电机中值相同
    // 速度谐波初始化
    speedRamp_init(&controlData->speedControl_VX, &controlData->speedControl_VY, &controlData->speedControl_WZ);
    // 功率斜波
    powerRamp_init(&controlData->PowerControl);
    chassis_function_init(&controlData->functionControl);
		chassis_KF_init();
}
/*******************************************************************************/

void chassis_moveState_update(chassisState_t* chassisState, controlData_t controlData, control_imuData_t imuData) 
{
    chassis_moveState_e* moveState = &chassisState->moveState;
    float realVX                   = controlData.realVX;
    float realVY                   = controlData.realVY;

    const float moveValue_VX = 0.2f;
    const float moveValue_VY = 0.2f;
    if (chassisState->moveMode != CHASSIS_GYRO) {
        if (fabs(realVX) < moveValue_VX && fabs(realVY) < moveValue_VY) {
            *moveState = CHASSIS_MOVE_STOP;
        } else if (realVX > moveValue_VX && fabs(realVY) < moveValue_VY) {
            *moveState = CHASSIS_MOVE_onlyFront;
        } else if (realVX > moveValue_VX && realVY > moveValue_VY) {
            *moveState = CHASSIS_MOVE_FrontRight;
        } else if (realVX > moveValue_VX && realVY < -moveValue_VY) {
            *moveState = CHASSIS_MOVE_FrontLeft;
        } else if (realVX < -moveValue_VX && fabs(realVY) < moveValue_VY) {
            *moveState = CHASSIS_MOVE_onlyBack;
        } else if (realVX < -moveValue_VX && realVY > moveValue_VY) {
            *moveState = CHASSIS_MOVE_BackRight;
        } else if (realVX < -moveValue_VX && realVY < -moveValue_VY) {
            *moveState = CHASSIS_MOVE_BackLeft;
        } else if (fabs(realVX) < moveValue_VX && realVY > moveValue_VY) {
            *moveState = CHASSIS_MOVE_onlyRight;

        } else if (fabs(realVX) < moveValue_VX && realVY < -moveValue_VY) {
            *moveState = CHASSIS_MOVE_onlyLeft;
        }
    } else {
        if (fabs(realVX) < moveValue_VX && fabs(realVY) < moveValue_VY) {
            *moveState = CHASSIS_GYRO_STOP;
        } else if (realVX > moveValue_VX && fabs(realVY) < moveValue_VY) {
            *moveState = CHASSIS_GYRO_onlyFront;
        } else if (realVX > moveValue_VX && realVY > moveValue_VY) {
            *moveState = CHASSIS_GYRO_FrontRight;
        } else if (realVX > moveValue_VX && realVY < -moveValue_VY) {
            *moveState = CHASSIS_GYRO_FrontLeft;
        } else if (realVX < -moveValue_VX && fabs(realVY) < moveValue_VY) {
            *moveState = CHASSIS_GYRO_onlyBack;
        } else if (realVX < -moveValue_VX && realVY > moveValue_VY) {
            *moveState = CHASSIS_GYRO_BackRight;
        } else if (realVX < -moveValue_VX && realVY < -moveValue_VY) {
            *moveState = CHASSIS_GYRO_BackLeft;
        } else if (fabs(realVX) < moveValue_VX && realVY > moveValue_VY) {
            *moveState = CHASSIS_GYRO_onlyRight;

        } else if (fabs(realVX) < moveValue_VX && realVY < -moveValue_VY) {
            *moveState = CHASSIS_GYRO_onlyLeft;
        }
    }
}
void chassis_pose_update(chassisState_t* state, control_imuData_t imuData) {
	#if CHASSIS == RUDDER_CHASSIS
	const float poseValue = 0.05f;
	#else
	const float poseValue = 0.15f;
	#endif	
    
    float poseAngle       = imuData.Angle_Y;
    float rollAngle       = imuData.Angle_X;
    // 绕Y轴旋转，Z轴朝向X轴为正
    if (fabs(poseAngle) <= poseValue) {
        state->movePose = CHASSIS_FAIL;
    } else if (poseAngle < -poseValue) {
        state->movePose = CHASSIS_SLOPE_UP; // 上坡，负方向移动
    } else if (poseAngle > poseValue) {
        state->movePose = CHASSIS_SLOPE_DOWN;
    }
    if (fabsf(rollAngle) > poseValue) {
        state->movePose = CHASSIS_SLOPE_ROLL;
    }
}
void chassis_DIRstate_update(chassis_DIRState_e* DIRState, float targetspeed, float realspeed) {
    float AdjustRealSpeed   = 0.4f; // 真实速度死区
    float AdjustTargetSpeed = 0.4f; // 目标速度死区
    if (fabs(realspeed) <= AdjustRealSpeed && fabs(targetspeed) <= AdjustTargetSpeed) {
        *DIRState = MOVE_STOP;
    } else if (fabs(realspeed) <= AdjustRealSpeed && targetspeed > AdjustTargetSpeed) {
        *DIRState = MOVE_ACCEL_POS; // 正方向加速
    } else if (fabs(realspeed) <= AdjustRealSpeed && targetspeed < -AdjustTargetSpeed) {
        *DIRState = MOVE_ACCEL_NEG;
    } else if (realspeed > AdjustRealSpeed && fabs(targetspeed) <= AdjustTargetSpeed) {
        *DIRState = MOVE_REDUCE_POS;
    } else if (realspeed < -AdjustRealSpeed && fabs(targetspeed) <= AdjustTargetSpeed) {
        *DIRState = MOVE_REDUCE_NEG;
    } else if (realspeed > AdjustRealSpeed && targetspeed > AdjustTargetSpeed) {
        *DIRState = MOVE_GO_POS;
    } else if (realspeed < -AdjustRealSpeed && targetspeed < -AdjustTargetSpeed) {
        *DIRState = MOVE_GO_NEG;
    } else if (realspeed > AdjustRealSpeed && targetspeed < -AdjustTargetSpeed) {
        *DIRState = MOVE_REVERSAL_POS;
    } else if (realspeed < -AdjustRealSpeed && targetspeed > AdjustTargetSpeed) {
        *DIRState = MOVE_REVERSAL_NEG;
    }
}

/**
 *@brief 底盘状态更新
 *
 * @param chassis_controlData
 */
void chassis_state_update(chassis_controlData_t* chassis_controlData) {

    // 2. 底盘姿态指示更新
    chassis_pose_update(&chassis_controlData->chassisState, chassis_controlData->control_imuData);

    // 3. 底盘前后平移状态指示更新
    chassis_DIRstate_update(&chassis_controlData->chassisState.moveFrontBack, chassis_controlData->controlData.targetVX,
                            chassis_controlData->controlData.realVX);

    // 4. 底盘左右平移状态指示更新
    chassis_DIRstate_update(&chassis_controlData->chassisState.moveRightLeft, chassis_controlData->controlData.targetVY,
                            chassis_controlData->controlData.realVY);

    // 5. 底盘整体运动状态指示更新
    chassis_moveState_update(&chassis_controlData->chassisState, chassis_controlData->controlData,
                             chassis_controlData->control_imuData);
}
/*******************************************************************************/
static float chassis_speedRamp_set(speedControl_t* speedControl, int8_t moveFlag) {
    float SpeedValueSet          = 0;
    speedControl->Ramp.max_value = speedControl->target_Limit;
    speedControl->Ramp.min_value = -speedControl->target_Limit;

    if (speedControl->addSpeedEnFlag == 1 && moveFlag == 1) {
        /*开启谐波加速了，并且正在使其运动*/
        // 正方向
        if (speedControl->Ramp.out >= 0) {
            SpeedValueSet = ramp_calc(&speedControl->Ramp, speedControl->target_add);
        } else {
            // 向反方向运动突然收到正方向指令
            SpeedValueSet          = 0;
            speedControl->Ramp.out = 0;
        }
    } else if (speedControl->addSpeedEnFlag == 1 && moveFlag == -1) {
        // 反方向
        if (speedControl->Ramp.out <= 0) {
            SpeedValueSet = ramp_calc(&speedControl->Ramp, -speedControl->target_add);
        } else {
            // 向正方向运动突然收到反向指令
            SpeedValueSet          = 0;
            speedControl->Ramp.out = 0;
        }
    } else if (moveFlag == 0 && speedControl->reduceSpeedEnFlag == 1) {
        // 刹车
        if (speedControl->Ramp.out > 0.2f) {
            SpeedValueSet = ramp_calc(&speedControl->Ramp, -speedControl->target_reduce);
        } else if (speedControl->Ramp.out < -0.2f) {
            SpeedValueSet = ramp_calc(&speedControl->Ramp, speedControl->target_reduce);
        } else {
            SpeedValueSet          = 0;
            speedControl->Ramp.out = 0;
        }
    } else {
        /*没开启谐波加速或者减速，运动*/
        if (moveFlag == 1) {
            SpeedValueSet = speedControl->Ramp.out = speedControl->target_Limit;
        } else if (moveFlag == -1) {
            SpeedValueSet = speedControl->Ramp.out = -speedControl->target_Limit;
        } else {
            SpeedValueSet          = 0;
            speedControl->Ramp.out = 0;
        }
    }
    return SpeedValueSet;
}
float square_ref = 0.5;
void chassis_KF_filter(float measure_vx,float measure_vy,float B){
	
	KF_vx.B = B;KF_vy.B = B;
	
	//&KF_vx,controlData->realVX,QEKF_G_ax,Accel_I_time
	kalmanPredict_od(&KF_vx,QEKF_G_ax);
	kalmanPredict_od(&KF_vy,QEKF_G_ay);
	
	static float v_xhat,v_measure;
	static float v_dif;
	static float SQ_vx,SQ_vy;
	
	static float P;
//	a = sqrt((QEKF_G_ax * QEKF_G_ax + QEKF_G_ay * QEKF_G_ay));
	v_xhat = sqrt((KF_vx.x_hat * KF_vx.x_hat + KF_vy.x_hat * KF_vy.x_hat));
	v_measure = sqrt((measure_vx * measure_vx + measure_vy * measure_vy));
	
	v_dif = fabs(v_xhat - v_measure);
	
	P = v_dif /0.01f;
	
	square_ref *= P;
	
	if(square_ref > 0.5f)
	{
		square_ref = 0.5f;
	}
	if(square_ref < 0.005f)
	{
		square_ref = 0.005f;
	}
	
	SQ_vx = square_test(&KF_vx,measure_vx,square_ref);
	SQ_vy = square_test(&KF_vy,measure_vy,square_ref);
	
	kalmanUpdate_od(&KF_vx,SQ_vx);
	kalmanUpdate_od(&KF_vy,SQ_vy);
}

/**
 *@brief 设置底盘目标速度
 */
void chassis_targetSpeed_get(chassis_controlData_t* chassis_controlData) {
    control_remoteData_t* remoteData = &chassis_controlData->control_remoteData;
    controlData_t* controlData       = &chassis_controlData->controlData;


    if (chassis_controlData->chassisState.moveMode == CHASSIS_NO_FOLLOW_YAW) {
        // 考虑遥控器与键盘共同作用
        controlData->VXValueSet = chassis_controlData->pcCmd.vx;
        controlData->VYValueSet = chassis_controlData->pcCmd.vy;
        controlData->WZValueSet = chassis_controlData->pcCmd.wz;
    } else if (chassis_controlData->chassisState.moveMode == CHASSIS_GYRO) {
        controlData->VXValueSet =
            chassis_speedRamp_set(&controlData->speedControl_VX, remoteData->moveForwaordBackFlag);
        controlData->VYValueSet = chassis_speedRamp_set(&controlData->speedControl_VY, remoteData->moveRightLeftFlag);
        controlData->WZValueSet = chassis_speedRamp_set(&controlData->speedControl_WZ, remoteData->moveGyroFlag);
    } else {
        controlData->VXValueSet =
            chassis_speedRamp_set(&controlData->speedControl_VX, remoteData->moveForwaordBackFlag);
        controlData->VYValueSet = chassis_speedRamp_set(&controlData->speedControl_VY, remoteData->moveRightLeftFlag);
        controlData->WZValueSet = chassis_speedRamp_set(&controlData->speedControl_WZ, remoteData->moveGyroFlag);
    }
}

/*******************************************************************************/
// 功率谐波加速
uint8_t chassis_powerRamp_set(chassis_mode_e moveMode, int8_t moveForwaordBackFlag, int8_t moveRightLeftFlag,
                           PowerControl_t* PowerControl) 
{
	uint8_t powerRampEndFlag = 0;
    static int8_t moveFlag_last = 0;
    PowerControl->PowerRamp.Ramp.max_value   =  PowerControl->PowerRamp.PowerRamp_Limit;

    if (PowerControl->PowerRamp.powerRampEnFlag == 1 && (moveForwaordBackFlag != 0 || moveRightLeftFlag != 0) &&
        moveMode != CHASSIS_GYRO) {
        if (moveForwaordBackFlag == 1 || moveRightLeftFlag == 1) {
            // 前进指令
            if (moveFlag_last == 0) {
                PowerControl->PowerRamp.Ramp.out        = PowerControl->PowerRamp.PowerRamp_start;
                PowerControl->PowerRamp.PowerRamp_set = PowerControl->PowerRamp.PowerRamp_start;
            } else {
                PowerControl->PowerRamp.PowerRamp_set = ramp_calc(&PowerControl->PowerRamp.Ramp, PowerControl->PowerRamp.PowerRamp_add);   
			}
        } else if (moveForwaordBackFlag == -1 || moveRightLeftFlag == -1) {
            if (moveFlag_last == 0) {
                PowerControl->PowerRamp.Ramp.out        = PowerControl->PowerRamp.PowerRamp_start;
                PowerControl->PowerRamp.PowerRamp_set = PowerControl->PowerRamp.PowerRamp_start;
            } else {
                PowerControl->PowerRamp.PowerRamp_set = ramp_calc(&PowerControl->PowerRamp.Ramp, PowerControl->PowerRamp.PowerRamp_add);
			}
        }
    } else {
        PowerControl->PowerRamp.PowerRamp_set = PowerControl->PowerRamp.PowerRamp_Limit;
    }
	
    moveFlag_last = moveForwaordBackFlag | moveRightLeftFlag;
	if( PowerControl->PowerRamp.PowerRamp_set == PowerControl->PowerRamp.PowerRamp_Limit){
	powerRampEndFlag = 1;
	}else{
	powerRampEndFlag = 0;
	}
	return powerRampEndFlag;
}
// 功率谐波加速
void chassis_targetpower_set(chassis_controlData_t* chassis_controlData) {
	
	 controlData_t* controlData     = &chassis_controlData->controlData;
	
    uint8_t powerRampEndFlag = chassis_powerRamp_set(
        chassis_controlData->chassisState.moveMode, chassis_controlData->control_remoteData.moveForwaordBackFlag,
        chassis_controlData->control_remoteData.moveRightLeftFlag, &chassis_controlData->controlData.PowerControl);
	
	// 三个条件必须全部满足
    // 1. 功率限制开关打开
    // 2. 功率限制值达到上限
    // 3. 下一时刻的输出有可能会超过功率限制值，需要对功率进行限制
    if (controlData->PowerControl.powerLoopSwitch == 1 && powerRampEndFlag == 1) {
    controlData->PowerControl.fixPower = PID_Calculate(&controlData->PowerControl.powerLoopPID, controlData->PowerControl.realPower_int,
                      controlData->PowerControl.PowerRamp.PowerRamp_Limit);
    }else {
        PID_Clear(&controlData->PowerControl.powerLoopPID);
		controlData->PowerControl.fixPower = 0;
    }
	controlData ->PowerControl.targetPower_out = controlData->PowerControl.fixPower +  controlData->PowerControl.PowerRamp.PowerRamp_set;
}

/*******************************************************************************/
/**
 *@brief 全向轮反向计算当前速度
 *
 */

float vx_dif,vy_dif;
void omni_realSpeed_get(chassis_controlData_t* chassis_controlData) {
	  static uint32_t DWT_CNT_GETrealspeed;
		static float last_wz;
    control_motorData_t* motorData = &chassis_controlData->control_motorData;
    controlData_t* controlData     = &chassis_controlData->controlData;
    float RealSpeed_M_S[4];
		
		
	
	  
		calculate_acceleration(imu_handler.imuData.Yaw_Angle,imu_handler.imuData.Pitch_Angle,imu_handler.imuData.Roll_Angle,
																	INS.Accel[1] , INS.Accel[0] , INS.Accel[2] ,
																	&G_ax , &G_ay );
		calculate_acceleration(imu_handler.imuData.Yaw_Angle,imu_handler.imuData.Pitch_Angle,imu_handler.imuData.Roll_Angle,
																	QEKF_INS.Accel[1] , QEKF_INS.Accel[0] , QEKF_INS.Accel[2] ,
																	&QEKF_G_ax , &QEKF_G_ay );
		
		
		INS_vx += Accel_I_time * G_ax;
		INS_vy += Accel_I_time * G_ay;
    for (int i = 0; i < 4; i++) {
        RealSpeed_M_S[i] = motorData->DriveRealSpeed[i] * DRIVE_WHEEL_RADIUS;
    }

    float k = 1.41421356f; // 根号2
		
		
		controlData->realVX = k * (RealSpeed_M_S[0] - RealSpeed_M_S[1] - RealSpeed_M_S[2] + RealSpeed_M_S[3]) / 4;
    controlData->realVY = k * (-RealSpeed_M_S[0] - RealSpeed_M_S[1] + RealSpeed_M_S[2] + RealSpeed_M_S[3]) / 4;

    controlData->realWZ = -((RealSpeed_M_S[0] + RealSpeed_M_S[1] + RealSpeed_M_S[2] + RealSpeed_M_S[3]) / 4);
		
		Accel_I_time = DWT_GetDeltaT(&DWT_CNT_GETrealspeed);
		
		QEKF_G_ay -= -3.2f * controlData->realWZ * controlData->realWZ + 4.9011f * (controlData->realWZ - last_wz);
		QEKF_G_ax -= 0.0656f * controlData->realWZ * controlData->realWZ - 14.6730f * (controlData->realWZ - last_wz);
		
		last_wz = controlData->realWZ ;
		chassis_KF_filter(controlData->realVX,controlData->realVY,Accel_I_time);

}


/**
 *@brief 舵轮反向计算当前速度
 *
 */
void rudder_realSpeed_get(chassis_controlData_t* chassis_controlData) {
    control_motorData_t* motorData = &chassis_controlData->control_motorData;
    controlData_t* controlData     = &chassis_controlData->controlData;
    static float speed_set[4]      = {0.0f, 0.0f, 0.0f, 0.0f};
    static float angle_compare[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
    static float speed_compare[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
    static float wheel_speed_x[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
    static float wheel_speed_y[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
    const float chassis_diameter   = sqrtf(powf(CHASSIS_WHEEL_X, 2) + powf(CHASSIS_WHEEL_Y, 2));
    const float co_cos             = CHASSIS_WHEEL_X / chassis_diameter;
    const float co_sin             = CHASSIS_WHEEL_Y / chassis_diameter;
	


    speed_set[0] = motorData->DriveTargetSpeed[0];
    speed_set[1] = -motorData->DriveTargetSpeed[1];
    speed_set[2] = -motorData->DriveTargetSpeed[2];
    speed_set[3] = motorData->DriveTargetSpeed[3];


    for (uint8_t i = 0; i < 4; i++) {
        if (speed_set[i] < 0) // 智能选择了
        {
            if (motorData->RudderRealAngle[i] >= 0)
                angle_compare[i] = motorData->RudderRealAngle[i] - PI;

            else if (motorData->RudderRealAngle[i] < 0)
                angle_compare[i] = motorData->RudderRealAngle[i] + PI;
        }

        else // 没有智能选择
        {
            angle_compare[i] = motorData->RudderRealAngle[i];
        }

        speed_compare[i] = fabs(motorData->DriveRealSpeed[i] * DRIVE_WHEEL_RADIUS);
        wheel_speed_x[i] = speed_compare[i] * arm_cos_f32(-angle_compare[i]);
        wheel_speed_y[i] = speed_compare[i] * arm_sin_f32(-angle_compare[i]);
    }

    controlData->realWZ =
        -((wheel_speed_x[0] - wheel_speed_x[2]) / (2 * co_sin) + (wheel_speed_x[3] - wheel_speed_x[1]) / (2 * co_sin) +
          (wheel_speed_y[2] - wheel_speed_y[0]) / (2 * co_cos) + (wheel_speed_y[3] - wheel_speed_y[1]) / (2 * co_cos)) /
        4; // m/s
    controlData->realWZ /= ((chassis_diameter / 2) * (2 * PI));
    controlData->realVX = (wheel_speed_x[0] + wheel_speed_x[1] + wheel_speed_x[2] + wheel_speed_x[3] -
                           2 * WHEEL_CORRECT * (controlData->realWZ) * (co_sin - co_cos)) /
                          4;
    controlData->realVY = (wheel_speed_y[0] + wheel_speed_y[1] + wheel_speed_y[2] + wheel_speed_y[3] -
                           2 * WHEEL_CORRECT * (controlData->realWZ) * (co_sin + co_cos)) /
                          4;
	
	// 计算运动方向与前方的角度
	controlData->realMoveDirection = atan2f(float_deadband(controlData->realVY, -0.1f, 0.1f),float_deadband( controlData->realVX, -0.1f, 0.1f));

}


/*******************************************************************************/

/**
 *@brief 小陀螺运动状态修正
 *
 * @param controlData
 * @param motorData
 * @param totalState
 */
void chassis_gyroAngleFix(controlData_t* controlData, control_motorData_t* motorData, chassisState_t totalState) {
	
#if CHASSIS == OMNI_CHASSIS_NEO
    float GyroAngleFix =
        PID_Calculate(&controlData->chassisGyroAngleFixPID, controlData->realVY, controlData->targetVY);
    if (totalState.moveFrontBack != MOVE_STOP) {
        if (totalState.moveState == CHASSIS_GYRO_onlyFront) {
            motorData->YawRealAngle -= (GyroAngleFix); //GyroAngleFix
        } else if (totalState.moveState == CHASSIS_GYRO_onlyBack) {
            motorData->YawRealAngle += (GyroAngleFix);
        }
    }
    motorData->YawRealAngle = rad_format(motorData->YawRealAngle + 0.26f);
#else
	// 按理说小陀螺偏移的原因是因为车体的自转速度无法立即降低到小陀螺平移时候的速度，因此逐渐降低WZ可以缓解小陀螺平移起步时候的偏移
	
		motorData->YawRealAngle = rad_format(motorData->YawRealAngle  +	(0.21f * controlData->realWZ - 0.0253f));

#endif
}

/**
 *@brief 底盘移动姿态计算
 */
void chassis_targetSpeed_set(chassis_controlData_t* chassis_controlData) {
    control_motorData_t* motorData = &chassis_controlData->control_motorData;
    controlData_t* controlData     = &chassis_controlData->controlData;
    chassisState_t totalState      = chassis_controlData->chassisState;
    // 底盘无力状态
    if (totalState.moveMode == CHASSIS_ZERO_FORCE) {

        controlData->targetVX = 0;
        controlData->targetVY = 0;
        controlData->targetWZ = 0;
    }
    // 底盘不跟随云台（舵步）
    else if (totalState.moveMode == CHASSIS_NO_FOLLOW_YAW) {

#ifdef DEBUG_MODE
		        // 旋转控制底盘速度方向，保证前进方向是云台方向，有利于运动平稳
        float sin_yaw = arm_sin_f32(motorData->YawRealAngle);
        float cos_yaw = arm_cos_f32(motorData->YawRealAngle);

        controlData->targetVX = cos_yaw * controlData->VXValueSet + sin_yaw * controlData->VYValueSet;
        controlData->targetVY = -sin_yaw * controlData->VXValueSet + cos_yaw * controlData->VYValueSet;

        // 跟随模式下相对角度为零
        motorData->YawTargetAngle = 0;
	    controlData->targetWZ = PID_Angle_Calculate(&controlData->chassisFollowAnglePID, motorData->YawRealAngle,
                                                    motorData->YawTargetAngle);
#else

        controlData->targetVX = controlData->VXValueSet;
        controlData->targetVY = controlData->VYValueSet;
        controlData->targetWZ = controlData->WZValueSet;
#endif
    }

    // 底盘跟随云台模式
    else if (totalState.moveMode == CHASSIS_FOLLOW_YAW) {

        // 旋转控制底盘速度方向，保证前进方向是云台方向，有利于运动平稳
        float sin_yaw = arm_sin_f32(motorData->YawRealAngle);
        float cos_yaw = arm_cos_f32(motorData->YawRealAngle);

        controlData->targetVX = cos_yaw * controlData->VXValueSet + sin_yaw * controlData->VYValueSet;
        controlData->targetVY = -sin_yaw * controlData->VXValueSet + cos_yaw * controlData->VYValueSet;

        // 跟随模式下相对角度为零
        motorData->YawTargetAngle = 0;
	    controlData->targetWZ = PID_Angle_Calculate(&controlData->chassisFollowAnglePID, motorData->YawRealAngle,
                                                    motorData->YawTargetAngle);

			
    }

    // 小陀螺模式
    if (totalState.moveMode == CHASSIS_GYRO) {
        if (chassis_controlData->controlData.functionControl.gyroAngleFixSwitch == 1) {
            chassis_gyroAngleFix(controlData, motorData, totalState);
        }
        // 旋转控制底盘速度方向，保证前进方向是云台方向，有利于运动平稳
        float sin_yaw = arm_sin_f32(motorData->YawRealAngle);
        float cos_yaw = arm_cos_f32(motorData->YawRealAngle);

        controlData->targetVX = cos_yaw * controlData->VXValueSet + sin_yaw * controlData->VYValueSet;
        controlData->targetVY = -sin_yaw * controlData->VXValueSet + cos_yaw * controlData->VYValueSet;

        controlData->targetWZ = controlData->WZValueSet;
    } else {
        // 谐波减速作用
        if (controlData->WZValueSet > 0.5f) {
            controlData->targetWZ = controlData->WZValueSet;
        }
    }
}

void chassis_unRoll_control(controlData_t* controlData) {
    /*急转时候平移速度减少留给移动旋转速度*/
    if (controlData->targetWZ > 1.0f) {
        controlData->targetVX *= 0.3f;
        controlData->targetVY *= 0.3f;
    }
}

/*******************************************************************************/
void chassis_motorSpeed_match(chassisState_t totalState, control_motorData_t* moterDate) {
    if (totalState.moveState != CHASSIS_GYRO && totalState.movePose != CHASSIS_FAIL) {
        // 非小陀螺模式下才能电机速度匹配
        float loadWheelSpeed;
        if (totalState.moveState == CHASSIS_MOVE_onlyFront || totalState.moveState == CHASSIS_MOVE_FrontRight ||
            totalState.moveState == CHASSIS_MOVE_FrontLeft) {
            /* 向前移动 */
            loadWheelSpeed = (fabs(moterDate->DriveRealSpeed[2]) + fabs(moterDate->DriveRealSpeed[3])) / 2;
            moterDate->DriveTargetSpeed[0] = loadWheelSpeed;
            moterDate->DriveTargetSpeed[1] = -loadWheelSpeed;

        } else if (totalState.moveState == CHASSIS_MOVE_onlyBack|| totalState.moveState == CHASSIS_MOVE_BackRight ||
            totalState.moveState == CHASSIS_MOVE_BackLeft) {
            /* 向后运动 */
            loadWheelSpeed = (fabs(moterDate->DriveRealSpeed[0]) + fabs(moterDate->DriveRealSpeed[1])) / 2;
            moterDate->DriveTargetSpeed[2] = loadWheelSpeed;
            moterDate->DriveTargetSpeed[3] = -loadWheelSpeed;

        } else if (totalState.moveState == CHASSIS_MOVE_onlyRight || totalState.moveState == CHASSIS_MOVE_FrontRight ||
            totalState.moveState == CHASSIS_MOVE_BackRight) {
            /* 向右运动 */
            loadWheelSpeed = (fabs(moterDate->DriveRealSpeed[1]) + fabs(moterDate->DriveRealSpeed[2])) / 2;
            moterDate->DriveTargetSpeed[0] = -loadWheelSpeed;
            moterDate->DriveTargetSpeed[3] = loadWheelSpeed;

        } else if (totalState.moveState == CHASSIS_MOVE_onlyLeft|| totalState.moveState == CHASSIS_MOVE_FrontLeft ||
            totalState.moveState == CHASSIS_MOVE_BackLeft) {
            /* 向左运动 */
            loadWheelSpeed = (fabs(moterDate->DriveRealSpeed[0]) + fabs(moterDate->DriveRealSpeed[3])) / 2;
            moterDate->DriveTargetSpeed[1] = loadWheelSpeed;
            moterDate->DriveTargetSpeed[2] = -loadWheelSpeed;
        }
    }
}

/**
 * @brief 底盘速度计算
 */
void omni_motorSpeed_calculate(chassis_controlData_t* chassis_controlData) {
    control_motorData_t* motorData = &chassis_controlData->control_motorData;
    controlData_t* controlData     = &chassis_controlData->controlData;

    const float bodyRadius = sqrtf(powf(CHASSIS_WHEEL_X, 2) + powf(CHASSIS_WHEEL_Y, 2)) / 2;

    // M/S
    float vx_set = controlData->targetVX;
    float vy_set = controlData->targetVY;
    // 将转/S换成 M/S
    float wz_set = controlData->targetWZ * 2 * PI * bodyRadius;

    const float k                  = 0.7071067811865f; // 2分之根号2
                                                       // WZ顺向与电机正转相反 故结算取反
    // 将 M/S 转换成 弧度制/S
    motorData->DriveTargetSpeed[0] = (k * vx_set - k * vy_set - wz_set) / DRIVE_WHEEL_RADIUS;
    motorData->DriveTargetSpeed[1] = (-k * vx_set - k * vy_set - wz_set) / DRIVE_WHEEL_RADIUS;
    motorData->DriveTargetSpeed[2] = (-k * vx_set + k * vy_set - wz_set) / DRIVE_WHEEL_RADIUS;
    motorData->DriveTargetSpeed[3] = (k * vx_set + k * vy_set - wz_set) / DRIVE_WHEEL_RADIUS;
    if (controlData->functionControl.speedMatchSwitch == 1 &&
        chassis_controlData->chassisState.moveMode != CHASSIS_GYRO) {
        chassis_motorSpeed_match(chassis_controlData->chassisState, motorData);
    }
}

///**
// *@brief 舵轮速度计算
// */
//void rudder_motorSpeed_calculate(chassis_controlData_t* chassis_controlData) {
//    // chassisState_t *totalState = &chassis_controlData->chassisState;
//    control_motorData_t* motorData = &chassis_controlData->control_motorData;
//    controlData_t* controlData     = &chassis_controlData->controlData;
//	static float fix_X = 0;
//	static float fix_y = 0;
//    // 将转/S换成 弧度/S
//    const float chassis_diameter = sqrtf(powf(CHASSIS_WHEEL_X, 2) + powf(CHASSIS_WHEEL_Y, 2));

//    const float co_cos = CHASSIS_WHEEL_X / chassis_diameter;
//    const float co_sin = CHASSIS_WHEEL_Y / chassis_diameter;
//    float vx_set       = controlData->targetVX; // M/S
//    float vy_set       = controlData->targetVY;
//    // 转/S ->M/S
//    float wz_set       = controlData->targetWZ * 2 * PI * (chassis_diameter / 2.0f);

//    float motor_wheel_speed_x[4];
//    float motor_wheel_speed_y[4];
//    float motor_wheel_speed_temp[4];

//    motor_wheel_speed_x[0] = vx_set - wz_set * co_sin;
//    motor_wheel_speed_x[1] = vx_set + wz_set * co_sin;
//    motor_wheel_speed_x[2] = vx_set + wz_set * co_sin;
//    motor_wheel_speed_x[3] = vx_set - wz_set * co_sin;

//    motor_wheel_speed_y[0] = vy_set + wz_set * co_cos;
//    motor_wheel_speed_y[1] = vy_set + wz_set * co_cos;
//    motor_wheel_speed_y[2] = vy_set - wz_set * co_cos;
//    motor_wheel_speed_y[3] = vy_set - wz_set * co_cos;

//    for (uint8_t i = 0; i < 4; i++) {
//        motorData->RudderTargetAngle[i] = atan2f(-motor_wheel_speed_y[i], motor_wheel_speed_x[i]); // 舵轮的角度
//        arm_sqrt_f32(pow(motor_wheel_speed_y[i], 2) + pow(motor_wheel_speed_x[i], 2),
//                     &motor_wheel_speed_temp[i]); // 求出驱动轮电机的速度
//    }
//    motorData->DriveTargetSpeed[0] = motor_wheel_speed_temp[0] / DRIVE_WHEEL_RADIUS; // M/S->弧度/S
//    motorData->DriveTargetSpeed[1] = -motor_wheel_speed_temp[1] / DRIVE_WHEEL_RADIUS;
//    motorData->DriveTargetSpeed[2] = -motor_wheel_speed_temp[2] / DRIVE_WHEEL_RADIUS;
//    motorData->DriveTargetSpeed[3] = motor_wheel_speed_temp[3] / DRIVE_WHEEL_RADIUS;
//	
//	    if (controlData->functionControl.speedMatchSwitch == 1 &&
//        chassis_controlData->chassisState.moveMode != CHASSIS_GYRO) {
//        chassis_motorSpeed_match(chassis_controlData->chassisState, motorData);
//    }
//}
/**
 *@brief 舵轮速度计算
 */
float fix_X = 0.015;
float fix_Y = -0.022;
void rudder_motorSpeed_calculate(chassis_controlData_t* chassis_controlData) {
    // chassisState_t *totalState = &chassis_controlData->chassisState;
    control_motorData_t* motorData = &chassis_controlData->control_motorData;
    controlData_t* controlData     = &chassis_controlData->controlData;
	 if(chassis_controlData->control_motorData.YawOffsetEcd == G_MOTOR_YAW_OFFSET_ECD){
		 fix_X = 0.015;
		 fix_Y = -0.022;
	}else{
		 fix_X = -0.015;
		 fix_Y = 0.022;
	}
	 float motor_1_X =  CHASSIS_WHEEL_X - fix_X;
	 float motor_2_X =  CHASSIS_WHEEL_X - fix_X;
	 float motor_3_X =  CHASSIS_WHEEL_X + fix_X;
	 float motor_4_X =  CHASSIS_WHEEL_X + fix_X;
	
	 float motor_1_Y =  CHASSIS_WHEEL_Y - fix_Y;
	 float motor_2_Y =  CHASSIS_WHEEL_Y + fix_Y;
	 float motor_3_Y =  CHASSIS_WHEEL_Y + fix_Y;
	 float motor_4_Y =  CHASSIS_WHEEL_Y - fix_Y;
	
    float chassis_diameter_1 = sqrtf(powf(motor_1_X, 2) + powf(motor_1_Y, 2));
    float chassis_diameter_2 = sqrtf(powf(motor_2_X, 2) + powf(motor_2_Y, 2));
    float chassis_diameter_3 = sqrtf(powf(motor_3_X, 2) + powf(motor_3_Y, 2));
    float chassis_diameter_4 = sqrtf(powf(motor_4_X, 2) + powf(motor_4_Y, 2));

    // 将转/S换成 弧度/S
	const float co_cos_1 = motor_1_X / chassis_diameter_1;
    const float co_sin_1 = motor_1_Y / chassis_diameter_1;
	
	const float co_cos_2 = motor_2_X / chassis_diameter_2;
    const float co_sin_2 = motor_2_Y / chassis_diameter_2;

	const float co_cos_3 = motor_3_X / chassis_diameter_3;
    const float co_sin_3 = motor_3_Y / chassis_diameter_3;

	const float co_cos_4 = motor_4_X / chassis_diameter_4;
    const float co_sin_4 = motor_4_Y / chassis_diameter_4;

    float vx_set       = controlData->targetVX; // M/S
    float vy_set       = controlData->targetVY;
	
    // 转/S ->M/S
    float wz_set_1       = controlData->targetWZ * 2 * PI * (chassis_diameter_1 / 2.0f);
	float wz_set_2       = controlData->targetWZ * 2 * PI * (chassis_diameter_2 / 2.0f);
	float wz_set_3       = controlData->targetWZ * 2 * PI * (chassis_diameter_3 / 2.0f);
	float wz_set_4       = controlData->targetWZ * 2 * PI * (chassis_diameter_4 / 2.0f);

    float motor_wheel_speed_x[4];
    float motor_wheel_speed_y[4];
    float motor_wheel_speed_temp[4];

    motor_wheel_speed_x[0] = vx_set - wz_set_1 * co_sin_1;
    motor_wheel_speed_x[1] = vx_set + wz_set_2 * co_sin_2;
    motor_wheel_speed_x[2] = vx_set + wz_set_3 * co_sin_3;
    motor_wheel_speed_x[3] = vx_set - wz_set_4 * co_sin_4;

    motor_wheel_speed_y[0] = vy_set + wz_set_1 * co_cos_1;
    motor_wheel_speed_y[1] = vy_set + wz_set_2 * co_cos_2;
    motor_wheel_speed_y[2] = vy_set - wz_set_3 * co_cos_3;
    motor_wheel_speed_y[3] = vy_set - wz_set_4 * co_cos_4;

    for (uint8_t i = 0; i < 4; i++) {
        motorData->RudderTargetAngle[i] = atan2f(-motor_wheel_speed_y[i], motor_wheel_speed_x[i]); // 舵轮的角度
        arm_sqrt_f32(pow(motor_wheel_speed_y[i], 2) + pow(motor_wheel_speed_x[i], 2),
                     &motor_wheel_speed_temp[i]); // 求出驱动轮电机的速度
    }
    motorData->DriveTargetSpeed[0] = motor_wheel_speed_temp[0] / DRIVE_WHEEL_RADIUS; // M/S->弧度/S
    motorData->DriveTargetSpeed[1] = -motor_wheel_speed_temp[1] / DRIVE_WHEEL_RADIUS;
    motorData->DriveTargetSpeed[2] = -motor_wheel_speed_temp[2] / DRIVE_WHEEL_RADIUS;
    motorData->DriveTargetSpeed[3] = motor_wheel_speed_temp[3] / DRIVE_WHEEL_RADIUS;
	
	    if (controlData->functionControl.speedMatchSwitch == 1 &&
        chassis_controlData->chassisState.moveMode != CHASSIS_GYRO) {
        chassis_motorSpeed_match(chassis_controlData->chassisState, motorData);
    }
}
/**
 *@brief 选取优弧而非劣弧，减少舵轮旋转角度
 */
void chassis_rudderAngle_selection(control_motorData_t* motorData) {
    float angle_compare_1, fabs_angle_compare_1;
    float angle_compare_2, fabs_angle_compare_2;

    for (uint8_t i = 0; i < 4; i++) {
        angle_compare_1 = motorData->RudderTargetAngle[i];

        if (angle_compare_1 >= 0) {
            angle_compare_2 = angle_compare_1 - PI;
        }

        else if (angle_compare_1 < 0) {
            angle_compare_2 = angle_compare_1 + PI;
        }
        fabs_angle_compare_1 = fabs(rad_format(angle_compare_1 - motorData->RudderRealAngle[i]));
        fabs_angle_compare_2 = fabs(rad_format(angle_compare_2 - motorData->RudderRealAngle[i]));

        if (fabs_angle_compare_1 > fabs_angle_compare_2) // 选最小到达路径
        {
            motorData->RudderTargetAngle[i] = angle_compare_2;
            motorData->DriveTargetSpeed[i] *= -1.0f;
        }
		
    }
}

uint8_t state_1;
uint8_t state_2;
uint8_t state_3;
uint8_t state_4;

void chassis_brake_control(chassis_controlData_t* chassis_controlData) 
{
    chassisState_t* totalState     = &chassis_controlData->chassisState;
    control_motorData_t* motorData = &chassis_controlData->control_motorData;
    controlData_t* controlData     = &chassis_controlData->controlData;

    static float motorLastRubberRealAngle[4] = {0};
		
    static int8_t count                      = -1;
		

    static float brakeBegin   = 0;
    static float brakeCurrent = 0;
	
    if ((totalState->moveMode != CHASSIS_GYRO) && controlData->targetVX == 0.0f && controlData->targetVX == 0.0f &&
        fabs(controlData->targetWZ) < 1.0f) {
        if (totalState->moveMode == CHASSIS_FOLLOW_YAW) {
					state_1 += 1;
            // 刹车未完成
            if ((fabs(controlData->realVX) > 1.0f || fabs(controlData->realVY) > 1.0f) &&
                controlData->functionControl.brakeFlag == 0) {
										controlData->functionControl.brakeFlag = 1;
										brakeBegin = brakeCurrent = xTaskGetTickCount();
										/*根据条件让四个电机顺序依次错位，错位后前两个电机即为前方电机*/
									
											if ((controlData->realVX) > 0.1f && fabs(controlData->realVY) < 0.1f) {
												count = 0;
											}else if ((fabs(controlData->realVX) < 0.1f && controlData->realVY < -0.1f)) {
												count = 1;
											} else if ((controlData->realVX < -0.1f && fabs(controlData->realVY) < 0.1f)) {
												count = 2;
											} else if ((fabs(controlData->realVX) < 0.1f && controlData->realVY > 0.1f)) {
												count = 3;
											}
											
											
            }
            // 开启刹车模式
            if (controlData->functionControl.brakeFlag == 1) {
							state_2 += 2;

                if ((brakeCurrent - brakeBegin) <= 1000.0f) {
                    brakeCurrent = xTaskGetTickCount();
																 for (uint8_t i = 0; i < 2; i++)
																 {
																	 //使前方两个6020电机保持开始刹车时的真实角度不变
																	 uint8_t index = (i + count) >= 4 ? (i + count) % 4 : i + count;
																	 motorData->DriveTargetSpeed[index] = motorData->DriveRealSpeed[index] * 0.9f;
																	 motorData->RudderTargetAngle[index] = motorLastRubberRealAngle[index];
																	}
                }
								
								
								
                // 如果刹车标志位亮起时间超出1s，熄灭刹车标识位
								
								
                else{
									
									state_3 += 3;
                    controlData->functionControl.brakeFlag = 0;
                    brakeBegin = brakeCurrent = 0;
                    count                     = 0;
                }

                // 小于1s则继续保持前轮角度

            }
        }
    } else {
        controlData->functionControl.brakeFlag = 0;
        // 非刹车模式下，时刻记录四个电机的真实角度
        for (uint8_t i = 0; i < 4; i++) {
            motorLastRubberRealAngle[i] = motorData->RudderRealAngle[i];
        }
    }
}

/*******************************************************************************/
/*上下坡重力补偿*/

float debug_pI, debug_rI;
void chassis_gravityfeedforward(chassis_controlData_t* chassis_controlData) {
    chassisState_t* chassisState           = &chassis_controlData->chassisState;
    control_motorData_t* control_motorData = &chassis_controlData->control_motorData;
    float pitchAngle                       = chassis_controlData->control_imuData.Angle_Y; // 倾斜角度
    float rollAngle                        = chassis_controlData->control_imuData.Angle_X;

    if (chassisState->movePose != CHASSIS_FAIL && chassisState->moveState == CHASSIS_MOVE_STOP) {
        // 不在小陀螺的情况下，不在平地的情况下
        float pI = -int16_constrain(15000 * pitchAngle, -16384, 16384);
        float rI = int16_constrain(15000 * rollAngle, -16384, 16384);

        debug_pI = pI;
        debug_rI = rI;

        control_motorData->DriveOutCurrent[0] =
            int16_constrain(control_motorData->DriveOutCurrent[0] + pI - rI, -16384, 16384);
        control_motorData->DriveOutCurrent[1] =
            int16_constrain(control_motorData->DriveOutCurrent[1] - pI - rI, -16384, 16384);
        control_motorData->DriveOutCurrent[2] =
            int16_constrain(control_motorData->DriveOutCurrent[2] - pI + rI, -16384, 16384);
        control_motorData->DriveOutCurrent[3] =
            int16_constrain(control_motorData->DriveOutCurrent[3] + pI + rI, -16384, 16384);
    }
}
/**
 *@brief 电机PID控制
 *

 */
void chassis_motorPID_control(chassis_controlData_t* chassis_controlData) {
    control_motorData_t* motorData = &chassis_controlData->control_motorData;
    controlData_t* controlData     = &chassis_controlData->controlData;
    static int8_t count            = -1;
    if (chassis_controlData->chassisState.moveMode == CHASSIS_ZERO_FORCE) {
        PID_Clear(&controlData->chassisFollowAnglePID);
        for (uint8_t i = 0; i < 4; i++) {
            PID_Clear(&controlData->motorDriveSpeedPID[i]);
            PID_Clear(&controlData->motorRudderAnglePID[i]);
            PID_Clear(&controlData->motorRudderSpeedPID[i]);
            motorData->DriveOutCurrent[i]  = 0;
            motorData->RudderOutCurrent[i] = 0;
        }
    } else {
        for (uint8_t i = 0; i < 4; i++) {
            // 计算PID
            motorData->RudderTargetSpeed[i] = PID_Angle_Calculate(
                &controlData->motorRudderAnglePID[i], motorData->RudderRealAngle[i], motorData->RudderTargetAngle[i]);

            motorData->RudderOutCurrent[i] = PID_Calculate(
                &controlData->motorRudderSpeedPID[i], motorData->RudderRealSpeed[i], motorData->RudderTargetSpeed[i]);

            motorData->DriveOutCurrent[i] = PID_Calculate(&controlData->motorDriveSpeedPID[i],
                                                          motorData->DriveRealSpeed[i], motorData->DriveTargetSpeed[i]);
        }
        /*根据条件让四个电机顺序依次错位，错位后前两个电机即为前方电机*/
        count = 1 * (fabs(controlData->realVX) < 0.1f && controlData->realVY < -0.1f) +
                2 * (controlData->realVX < -0.1f && fabs(controlData->realVY) < 0.1f) +
                3 * (fabs(controlData->realVX) < 0.1f && controlData->realVY > 0.1f);
        if (controlData->functionControl.brakeFlag == 1 &&
            chassis_controlData->chassisState.movePose == CHASSIS_SLOPE_DOWN) {

            for (uint8_t i = 0; i < 2; i++) {
                // 使前方两个6020电机保持开始刹车时的真实角度不变
                uint8_t index                     = (i + count) >= 4 ? (i + count) % 4 : i + count;
                motorData->DriveOutCurrent[index] = 0;
            }
        }
        if (chassis_controlData->controlData.functionControl.gravityfeedforwardSwitch == 1) {
            chassis_gravityfeedforward(chassis_controlData);
        }
    }
}

void chassis_omni_control(chassis_controlData_t* chassis_controlData) {
    // 1. 更新底盘状态指示
    chassis_state_update(chassis_controlData);

    // 2. 获取底盘当前速度
    omni_realSpeed_get(chassis_controlData);

    // 3. 根据遥控器指令设置底盘目标速度
    chassis_targetSpeed_get(chassis_controlData);

    // 4. 将遥控器的云台坐标系速度转换为底盘坐标系速度
    chassis_targetSpeed_set(chassis_controlData);

    // 5. 电机转速解算
    omni_motorSpeed_calculate(chassis_controlData);

    // 6. 根据PID计算电机输出电流
    chassis_motorPID_control(chassis_controlData);

    // 7. 设置功率斜波加速
    chassis_targetpower_set(chassis_controlData);
}
void chassis_rudder_control(chassis_controlData_t* chassis_controlData) {

    chassis_state_update(chassis_controlData);

    rudder_realSpeed_get(chassis_controlData);

    chassis_targetSpeed_get(chassis_controlData);

    chassis_targetSpeed_set(chassis_controlData);

    rudder_motorSpeed_calculate(chassis_controlData);

    chassis_rudderAngle_selection(&chassis_controlData->control_motorData); // 优劣弧选择

    chassis_brake_control(chassis_controlData);

    chassis_motorPID_control(chassis_controlData);

    chassis_targetpower_set(chassis_controlData);
}
