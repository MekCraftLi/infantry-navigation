/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               gimbal_control.c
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
#include "gimbal_control.h"
#include "user_lib.h"


/************************************宏定义*************************************/
// 掉头云台速度
#define TURN_SPEED 0.005f


/***********************************数据声明************************************/



/***********************************函数声明************************************/



/***********************************全局变量************************************/

/***********************************函数定义************************************/


/*******************************用户数据定义*************************************/

/***********************************接口赋值*************************************/

/******************************************************************************/

void gimbal_control_init(gimbal_control_t* gimbalControl) {
    gimbal_controlData_t* const controlData       = &gimbalControl->controlData;
    gimbal_motorData_interface_t* const motorData = &gimbalControl->motorData_interface;

    PID_Init(&controlData->YawAnglePID, YAW_ANGLE_PID_MAX_OUT, YAW_ANGLE_PID_MAX_IOUT, 0.0f, YAW_ANGLE_PID_KP,
             YAW_ANGLE_PID_KI, YAW_ANGLE_PID_KD, 0.0f, 0.0f, 0.0007957747154595f, 0.0f, 4, 0x11);
    PID_Init(&controlData->YawSpeedPID, YAW_SPEED_PID_MAX_OUT, YAW_SPEED_PID_MAX_IOUT, 0.0f, YAW_SPEED_PID_KP,
             YAW_SPEED_PID_KI, YAW_SPEED_PID_KD, 0.0f, 0.0f, 0.0007957747154595f, 0.0f, 4, 0x11);

    PID_Init(&controlData->YawAnglePID_PC_Continue, PC_CONTINUE_YAW_ANGLE_PID_MAX_OUT, PC_CONTINUE_YAW_ANGLE_PID_MAX_IOUT, 0.0f,
             PC_CONTINUE_YAW_ANGLE_PID_KP, PC_CONTINUE_YAW_ANGLE_PID_KI, PC_CONTINUE_YAW_ANGLE_PID_KD, 0.0f, 0.0f, 0.0007957747154595f, 0.0f, 4,
             0x13);
    PID_Init(&controlData->YawSpeedPID_PC_Continue, PC_CONTINUE_YAW_SPEED_PID_MAX_OUT, PC_CONTINUE_YAW_SPEED_PID_MAX_IOUT, 0.0f,
             PC_CONTINUE_YAW_SPEED_PID_KP, PC_CONTINUE_YAW_SPEED_PID_KI, PC_CONTINUE_YAW_SPEED_PID_KD, 0.0f, 0.0f, 0.0007957747154595f, 0.0f, 4,
             0x11);

    PID_Init(&controlData->PitchAnglePID, PITCH_ANGLE_PID_MAX_OUT, PITCH_ANGLE_PID_MAX_IOUT, 0.0f, PITCH_ANGLE_PID_KP,
             PITCH_ANGLE_PID_KI, PITCH_ANGLE_PID_KD, 0.0f, 0.0f, 0.001061032953945968f, 0.0f, 4, 0x11);
	
	PID_Init(&controlData->YawAnglePID_PC_Single, PC_SINGLE_YAW_ANGLE_PID_MAX_OUT, PC_SINGLE_YAW_ANGLE_PID_MAX_IOUT, 0.0f,
			PC_SINGLE_YAW_ANGLE_PID_KP, PC_SINGLE_YAW_ANGLE_PID_KI, PC_SINGLE_YAW_ANGLE_PID_KD, 0.0f, 0.0f,  0.0007957747154595f, 0.0f, 4,
             0x11);
			 
	PID_Init(&controlData->YawSpeedPID_PC_Single, PC_SINGLE_YAW_SPEED_PID_MAX_OUT, PC_SINGLE_YAW_SPEED_PID_MAX_IOUT, 0.0f,
             PC_SINGLE_YAW_SPEED_PID_KP, PC_SINGLE_YAW_SPEED_PID_KI, PC_SINGLE_YAW_SPEED_PID_KD, 0.0f, 0.0f, 0.0007957747154595f, 0.0f, 4,
             0x11);
			 
	PID_Init(&controlData->YawAnglePID_PC_Sign, PC_SIGN_YAW_ANGLE_PID_MAX_OUT, PC_SIGN_YAW_ANGLE_PID_MAX_IOUT, 0.0f,
			PC_SIGN_YAW_ANGLE_PID_KP, PC_SIGN_YAW_ANGLE_PID_KI, PC_SIGN_YAW_ANGLE_PID_KD, 0.0f, 0.0f,0.0007957747154595f, 0.0f, 4,
             0x11);
			 
	PID_Init(&controlData->YawSpeedPID_PC_Sign, PC_SIGN_YAW_SPEED_PID_MAX_OUT, PC_SIGN_YAW_SPEED_PID_MAX_IOUT, 0.0f,
			PC_SIGN_YAW_SPEED_PID_KP, PC_SIGN_YAW_SPEED_PID_KI, PC_SIGN_YAW_SPEED_PID_KD, 0.0f, 0.0f,0.0007957747154595f, 0.0f, 4,
             0x11);

    motorData->PitchMaxAngle = PITCH_ABSOLUTE_ANGLE_MAX;
    motorData->PitchMinAngle = PITCH_ABSOLUTE_ANGLE_MIN;

    LowPassFilter_Init(&controlData->PitchFilter, 5, 0.001f); // 10Hz截止频率

    controlData->functionSwitch.pitchGCompSwitch  = PITCH_GCOMPSWITCH;
    controlData->functionSwitch.yawGyroCompSwitch = YAW_GYROCOMPSWITCH;
    controlData->functionSwitch.yawPcCompSwitch   = YAW_PCCOMPSWITCH;
	controlData->functionSwitch.pitchPcCompSwitch = PITCH_PCCOMPSWITCH;

    controlData->pitchMitPID.kp                   = PITCH_MIT_PID_KP;
    controlData->pitchMitPID.kd                   = PITCH_MIT_PID_KD;
	controlData->pitchMitPID.accelK               = PITCH_MIT_ACCEL_K;

    controlData->yawCurrentKp                     = PC_YAW_CURRENT_KP;
}

/*
********************************************************************************
*/

void gimbal_realSpeed_get(gimbal_control_t* gimbalControl) {
    gimbal_controlData_t* const controlData   = &gimbalControl->controlData;
    gimbal_imuData_interface_t* const imuData = &gimbalControl->imuData_interface;

    controlData->realPitchSpeed               = imuData->PitchSpeed;
    controlData->realYawSpeed                 = imuData->YawSpeed;
}

void gimbal_realAngle_get(gimbal_control_t* gimbalControl) {
    gimbal_controlData_t* const controlData   = &gimbalControl->controlData;
    gimbal_imuData_interface_t* const imuData = &gimbalControl->imuData_interface;

    controlData->realYawAngle                 = imuData->YawAngle;
    controlData->realPitchAngle               = imuData->PitchAngle;
}

/**
 *@brief 云台Yaw轴和Pitch轴目标角度
 *
 */
void gimbal_targetAngle_get(gimbal_control_t* gimbalControl) {
    gimbal_controlData_t* const controlData         = &gimbalControl->controlData;
    gimbal_pcData_interface_t* const pcData         = &gimbalControl->pcData_interface;
    gimbal_remoteData_interface_t* const remoteData = &gimbalControl->remoteData_interface;
    static gimbal_mode_e gimbalMode_last            = GIMBAL_MODE_ZERO_FORCE;

    if (gimbalControl->gimbalMode == GIMBAL_MODE_ZERO_FORCE || gimbalMode_last != gimbalControl->gimbalMode) {
        controlData->YawAngleValueSet   = controlData->realYawAngle;
        controlData->PitchAngleValueSet = controlData->realPitchAngle;

    } else if (gimbalControl->gimbalMode == GIMBAL_MODE_IMU) {
        controlData->YawAngleValueSet += remoteData->YawAngleAddValue;
        controlData->PitchAngleValueSet += remoteData->PitchAngleAddValue;

    } else if (gimbalControl->gimbalMode == GIMBAL_MODE_PC) {
#ifdef DEBUG_MODE
		  controlData->YawAngleValueSet += remoteData->YawAngleAddValue;
        controlData->PitchAngleValueSet += remoteData->PitchAngleAddValue;		
#else
        controlData->YawAngleValueSet   = pcData->YawAngleValue;
        controlData->PitchAngleValueSet = pcData->PitchAngleValue;
#endif
    }
    gimbalMode_last = gimbalControl->gimbalMode;
}


/*
********************************************************************************
*/

/**
 *@brief 云台Yaw轴和Pitch轴目标角度设置
 *
 */
void gimbal_targetAngle_set(gimbal_control_t* gimbalControl) {
    gimbal_controlData_t* const controlData       = &gimbalControl->controlData;
    gimbal_motorData_interface_t* const motorData = &gimbalControl->motorData_interface;
    gimbal_imuData_interface_t* const imuData     = &gimbalControl->imuData_interface;
    float gimbalPitchAngleSet;

    // 以电机的最大最小角度为界限，去限制角度设定值
    motorData->PitchRelativeAngle =
        LowPassFilter_Update(&controlData->PitchFilter, imuData->PitchAngle - motorData->PitchRealAngle);
    if (controlData->PitchAngleValueSet - motorData->PitchRelativeAngle > motorData->PitchMaxAngle) {
        gimbalPitchAngleSet = motorData->PitchMaxAngle + motorData->PitchRelativeAngle;
    } else if (controlData->PitchAngleValueSet - motorData->PitchRelativeAngle < motorData->PitchMinAngle) {
        gimbalPitchAngleSet = motorData->PitchMinAngle + motorData->PitchRelativeAngle;
    } else {
        gimbalPitchAngleSet = controlData->PitchAngleValueSet;
    }

    controlData->targrtYawAngle     = rad_format(controlData->YawAngleValueSet);
    controlData->PitchAngleValueSet = controlData->targrtPitchAngle = rad_format(gimbalPitchAngleSet);
}
/*
********************************************************************************
*/
void gimbal_turnMove(uint8_t* turnFlag, float YawRealAngle, float* YawTargetAngle) {
    static uint8_t turnEnable = 0;
    static float YawEndAngle  = 0;

    if (*turnFlag == 1) {
        if (0 == turnEnable) {
            turnEnable  = 1;
            YawEndAngle = rad_format(YawRealAngle + PI);
        }
    }
    if (1 == turnEnable) {
        // 控制掉头的目标值
        if (YawEndAngle - YawRealAngle > 0.0f) // 弧度格式化为-PI~PI
        {
            *YawTargetAngle += TURN_SPEED; // 每次改变的角度
        } else {
            *YawTargetAngle -= TURN_SPEED;
        }
        if (fabs(rad_format(YawEndAngle - YawRealAngle)) < 0.1f) {
            turnEnable = 0;
            *turnFlag  = 0;
        }
    }
}

/*
********************************************************************************
*/

/**
 *@brief 云台Pitch轴重力补偿电流
 *
 * @param MotorPitchrealAngle
 * @return float
 */
float gimbal_pitch_GCompCurrent(float MotorPitchrealAngle) {

    float pitch_GCompCurrent = 0;

    pitch_GCompCurrent       = 2.2f * cosf(MotorPitchrealAngle);

    return pitch_GCompCurrent;
}



/**
 *@brief 云台Yaw轴电机前馈电压
 *
 * @param motorYawRealSpeed
 * @return float
 */
float debug_yawForward;

float gimbal_yaw_feedforward(gimbal_control_t* gimbalControl) {
    gimbal_controlData_t* const controlData           = &gimbalControl->controlData;
	gimbal_chassisData_interface_t* const chassisData = &gimbalControl->chassisData_interface;
	gimbal_motorData_interface_t* const motorData = &gimbalControl->motorData_interface;

    gimbal_pcData_interface_t* const pcData           = &gimbalControl->pcData_interface;

    float pc_feedForward;
		float gyroFeedforward;
		if (controlData->functionSwitch.yawGyroCompSwitch == 1 && chassisData->chassisMode == CHASSIS_GYRO) {
			gyroFeedforward = (chassisData->WZSpeed * 2 * PI - motorData->YawRealSpeed) * 3500;
		} else {
			gyroFeedforward = 0;
		}

#ifndef DEBUG_MODE
    if (controlData->functionSwitch.yawPcCompSwitch == 1 && gimbalControl->gimbalMode == GIMBAL_MODE_PC) {
		
        pc_feedForward = -controlData->yawCurrentKp * pcData->yawAccel;
		
    } else {
        pc_feedForward = 0;
    }
#endif
    return pc_feedForward + gyroFeedforward;
		
}

/*
********************************************************************************
*/

/**
 * @brief 云台电机PID控制
 *

 */
#define OUT_OF_REMOTE    0
#define SWEEP_SINE_SPEED 0
#define PC_TEST          0
#define PC_TEST_DIFF     0
#define PC_TEST_FEEDFRO  1

#if PC_TEST_FEEDFRO && OUT_OF_REMOTE
float pcTestData      = 0;
float feedforwardCtrl = 1;
float speedKp         = 40000;
float accelKp         = 600;
float omega;
float accel;
#endif


// PID控制
void gimbal_motorPID_control(gimbal_control_t* gimbalControl) {

    gimbal_controlData_t* const controlData         = &gimbalControl->controlData;
    gimbal_motorData_interface_t* const motorData   = &gimbalControl->motorData_interface;
    gimbal_pcData_interface_t* const pcData         = &gimbalControl->pcData_interface;
	gimbal_chassisData_interface_t* const chassisData = &gimbalControl->chassisData_interface;
    PID_t *ShootPID_YAW_ANGLE = 0;
	PID_t *ShootPID_YAW_SPEED = 0;
#if OUT_OF_REMOTE
    static gimbal_mode_e lastMode;
#endif /* OUT_OF_REMOTE */

    if (gimbalControl->gimbalMode == GIMBAL_MODE_ZERO_FORCE) {

        motorData->YawOutCurrent   = 0;
        motorData->PitchOutCurrent = 0;

        PID_Clear(&controlData->PitchAnglePID);
        PID_Clear(&controlData->YawAnglePID);
        PID_Clear(&controlData->YawSpeedPID);
        PID_Clear(&controlData->YawAnglePID_PC_Continue);
        PID_Clear(&controlData->YawAnglePID_PC_Continue);
    }
#ifndef DEBUG_MODE
	else if (gimbalControl->gimbalMode == GIMBAL_MODE_IMU) {
#endif	
#if 1
        controlData->targrtYawSpeed =
            PID_Calculate_Angle(&controlData->YawAnglePID, controlData->realYawAngle, controlData->targrtYawAngle);
#elif 1
        controlData->targrtYawSpeed = -chassisData->WZSpeed;
#endif
		
			
			
#if 1
        motorData->YawOutCurrent =
            -PID_Calculate(&controlData->YawSpeedPID, controlData->realYawSpeed, controlData->targrtYawSpeed)
			+  gimbal_yaw_feedforward(gimbalControl);

#else
        motorData->YawOutCurrent = gimbal_yaw_feedforward(gimbalControl);

#endif

        motorData->YawOutCurrent = fp32_constrain(motorData->YawOutCurrent, -16384, 16384);


        controlData->targrtPitchSpeed = PID_Calculate_Angle(&controlData->PitchAnglePID, controlData->realPitchAngle,
                                                            controlData->targrtPitchAngle);
        if (controlData->functionSwitch.pitchGCompSwitch == 1) {
            controlData->extraPitchCurrent = gimbal_pitch_GCompCurrent(controlData->realPitchAngle - 0.1f);
        } else {
            controlData->extraPitchCurrent = 0;
        }

#ifndef DEBUG_MODE
		
		
    } else if (gimbalControl->gimbalMode == GIMBAL_MODE_PC) {	
		
        /* PC模式-----------------------------------------------------------------------------------------------------*/
		if(pcData->singleMode == 1) {
			if(pcData->aimMode < 2){
				//装甲板
			ShootPID_YAW_ANGLE = &controlData->YawAnglePID_PC_Single;
			ShootPID_YAW_SPEED = &controlData->YawSpeedPID_PC_Single;
				
			PID_Clear(&controlData->YawAnglePID_PC_Continue);
			PID_Clear(&controlData->YawSpeedPID_PC_Continue);
			PID_Clear(&controlData->YawAnglePID_PC_Sign);
			PID_Clear(&controlData->YawSpeedPID_PC_Sign);
			}else{
				//打符
			ShootPID_YAW_ANGLE = &controlData->YawAnglePID_PC_Sign;
			ShootPID_YAW_SPEED = &controlData->YawSpeedPID_PC_Sign;
				
			PID_Clear(&controlData->YawAnglePID_PC_Continue);
			PID_Clear(&controlData->YawSpeedPID_PC_Continue);
			PID_Clear(&controlData->YawAnglePID_PC_Single);
			PID_Clear(&controlData->YawSpeedPID_PC_Single);
			}
		}else{
		    ShootPID_YAW_ANGLE = &controlData->YawAnglePID_PC_Continue;
			ShootPID_YAW_SPEED = &controlData->YawSpeedPID_PC_Continue;
			
			PID_Clear(&controlData->YawAnglePID_PC_Sign);
			PID_Clear(&controlData->YawSpeedPID_PC_Sign);
			PID_Clear(&controlData->YawAnglePID_PC_Single);
			PID_Clear(&controlData->YawSpeedPID_PC_Single);
		}
			// PID计算
		controlData->targrtYawSpeed =
				PID_Calculate_Angle(ShootPID_YAW_ANGLE, controlData->realYawAngle, controlData->targrtYawAngle);
			
	    motorData->YawOutCurrent =
            -PID_Calculate(ShootPID_YAW_SPEED, controlData->realYawSpeed, controlData->targrtYawSpeed) 
			+ gimbal_yaw_feedforward(gimbalControl);;
			
		if (controlData->functionSwitch.yawPcCompSwitch == 1 ) {
           controlData->targrtYawSpeed += pcData->yawSpeed;
		} 

        motorData->YawOutCurrent = fp32_constrain(motorData->YawOutCurrent, -16384, 16384);

        controlData->targrtPitchSpeed = PID_Calculate_Angle(&controlData->PitchAnglePID, controlData->realPitchAngle,
                                                            controlData->targrtPitchAngle);
		
        if (controlData->functionSwitch.pitchGCompSwitch == 1) {
            controlData->extraPitchCurrent = gimbal_pitch_GCompCurrent(controlData->realPitchAngle);
        } else {
            controlData->extraPitchCurrent = 0;
        }

    }
#endif
}

/*
********************************************************************************
*/
void gimbal_control(gimbal_control_t* gimbalControl) {
    gimbal_realSpeed_get(gimbalControl);
    gimbal_realAngle_get(gimbalControl);
    gimbal_targetAngle_get(gimbalControl);
    gimbal_turnMove(&gimbalControl->remoteData_interface.turnFlag, gimbalControl->controlData.realYawAngle,
                    &gimbalControl->controlData.YawAngleValueSet);
    gimbal_targetAngle_set(gimbalControl);

    gimbal_motorPID_control(gimbalControl);
}
