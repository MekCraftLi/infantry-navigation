/******************************** Copyright (h)*********************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               chassis_control.h
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-10
** @note:
**------------------------------------------------------------------------------
** @copyright:
*******************************************************************************/
#ifndef __GIMBAL_CONTROL_H
#define __GIMBAL_CONTROL_H





/************************************头文件*************************************/
#include "MyMathTools.h"
#include "arm_math.h"
#include "controller.h"
#include "init.h"
#include "stdio.h"
#include "user_lib.h"



/************************************宏定义*************************************/
#define YAW_OFFSET_ECD           G_GIMBAL_YAW_OFFSET_ECD
// 看绝对值角度
#define PITCH_ABSOLUTE_ANGLE_MAX G_GIMBAL_PITCH_ABSOLUTE_ANGLE_MAX
#define PITCH_ABSOLUTE_ANGLE_MIN G_GIMBAL_PITCH_ABSOLUTE_ANGLE_MIN

// pitch轴力矩
#define PITCH_M                  G_PITCH_M
#define PITCH_L                  G_PITCH_L
#define GRAVITY                  G_GRAVITY
#define KT                       G_KT
#define ALPHA                    G_ALPHA
/***********************************接口数据声明*********************************/

typedef enum {
    GIMBAL_MODE_ZERO_FORCE = 0, // 无力模式
    GIMBAL_MODE_IMU,            // 陀螺仪模式，用陀螺仪反馈
    GIMBAL_MODE_PC,             // PC辅助瞄准
} gimbal_mode_e;

typedef enum {
    CHASSIS_ZERO_FORCE,    // 底盘没有力,可以推动
    CHASSIS_NOMOVE,        // 底盘有电
    CHASSIS_NO_FOLLOW_YAW, // 底盘有旋转速度控制
    CHASSIS_FOLLOW_YAW,    // 底盘会跟随云台相对角度
    CHASSIS_GYRO,          // 底盘小陀螺
} chassis_mode_e;

typedef struct {
    float YawAngleAddValue;
    float PitchAngleAddValue;
    uint8_t turnFlag;
} gimbal_remoteData_interface_t;


#ifdef DEBUG_MODE

typedef struct {
	float vx;
	float vy;
	float wz;	
} gimbal_pcData_interface_t;


#else
typedef struct {
    float YawAngleValue;
    float PitchAngleValue;
    float yawSpeed;
    float yawAccel;
	float pitchSpeed;
	float pitchAccel;
    uint8_t identifyFlag;
    uint8_t singleMode;
	uint8_t aimMode;
} gimbal_pcData_interface_t;
#endif


typedef struct {
    float PitchSpeed;
    float PitchAngle;
    float YawSpeed;
    float YawAngle;
} gimbal_imuData_interface_t;

typedef struct {
    float PitchMaxAngle;
    float PitchMinAngle;

    float PitchRealAngle;
    float PitchRelativeAngle;
    float PitchRealSpeed;
    float PitchTargrtAngle;
    float PitchOutCurrent;

    float YawRealSpeed;
    float YawRealAngle;
    float YawOutCurrent;
} gimbal_motorData_interface_t;

typedef struct {
    float WZSpeed;
    chassis_mode_e chassisMode;
    float speed;
    float direction;
} gimbal_chassisData_interface_t;

typedef struct {

    PID_t YawAnglePID;
    PID_t YawSpeedPID;
    PID_t PitchAnglePID;
    PID_t YawAnglePID_PC_Continue;
    PID_t YawSpeedPID_PC_Continue;
	PID_t YawSpeedPID_PC_Single;
	PID_t YawAnglePID_PC_Single;
	PID_t YawAnglePID_PC_Sign;
	PID_t YawSpeedPID_PC_Sign;
	
    struct {
        float kp;
        float kd;
		float accelK;
    } pitchMitPID;

    float yawCurrentKp;

    float targrtYawAngle;
    float targrtYawSpeed;

    float targrtPitchAngle;
    float targrtPitchSpeed;

    float realYawAngle;
    float realYawSpeed;

    float realPitchAngle;
    float realPitchSpeed;

    float extraPitchCurrent;

    float YawAngleValueSet;
    float PitchAngleValueSet;

    LowPassFilterTypeDef PitchFilter; // 低通滤波

    struct {
		uint8_t pitchPcCompSwitch;
        uint8_t pitchGCompSwitch;
        uint8_t yawGyroCompSwitch;
        uint8_t yawPcCompSwitch;
    } functionSwitch;
	
} gimbal_controlData_t;


typedef struct {

    gimbal_mode_e gimbalMode;
    gimbal_remoteData_interface_t remoteData_interface;
    gimbal_pcData_interface_t pcData_interface;
    gimbal_imuData_interface_t imuData_interface;
    gimbal_motorData_interface_t motorData_interface;
    gimbal_chassisData_interface_t chassisData_interface;

    gimbal_controlData_t controlData;

} gimbal_control_t;


/***********************************接口函数声明*********************************/
void gimbal_control_init(gimbal_control_t* gimbalControl);
void gimbal_control(gimbal_control_t* gimbalControl);
/******************************************************************************/



#endif // __CHASSIS_CONTROL_H
