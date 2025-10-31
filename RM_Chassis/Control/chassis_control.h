/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               chassis_control.h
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
#ifndef __CHASSIS_CONTROL_H
#define __CHASSIS_CONTROL_H





/************************************头文件*******************************************/
#include "arm_math.h"
#include "controller.h"
#include "init.h"
#include "MyMathTools.h"
#include "stdio.h"

/************************************宏定义*******************************************/
#define CHASSIS_TASK_DELAY_TIME           G_CHASSIS_TASK_DELAY_TIME

// 速度谐波
#define CHASSIS_VX_SPEED_ADD_EN           G_CHASSIS_VX_SPEED_ADD_EN
#define CHASSIS_VY_SPEED_ADD_EN           G_CHASSIS_VY_SPEED_ADD_EN
#define CHASSIS_WZ_SPEED_ADD_EN           G_CHASSIS_WZ_SPEED_ADD_EN

#define CHASSIS_VX_SPEED_RED_EN           G_CHASSIS_VX_SPEED_RED_EN
#define CHASSIS_VY_SPEED_RED_EN           G_CHASSIS_VY_SPEED_RED_EN
#define CHASSIS_WZ_SPEED_RED_EN           G_CHASSIS_WZ_SPEED_RED_EN

#define CHASSIS_VX_SPEED_LIMIT            G_CHASSIS_VX_SPEED_LIMIT
#define CHASSIS_VY_SPEED_LIMIT            G_CHASSIS_VY_SPEED_LIMIT
#define CHASSIS_WZ_SPEED_LIMIT            G_CHASSIS_WZ_SPEED_LIMIT

#define CHASSIS_VX_SPEED_ADD              G_CHASSIS_VX_SPEED_ADD
#define CHASSIS_VY_SPEED_ADD              G_CHASSIS_VY_SPEED_ADD
#define CHASSIS_WZ_SPEED_ADD              G_CHASSIS_WZ_SPEED_ADD

#define CHASSIS_VX_SPEED_REDUCE           G_CHASSIS_VX_SPEED_REDUCE
#define CHASSIS_VY_SPEED_REDUCE           G_CHASSIS_VY_SPEED_REDUCE
#define CHASSIS_WZ_SPEED_REDUCE           G_CHASSIS_WZ_SPEED_REDUCE
// 功率谐波
#define CHASSIS_POWER_EN                  G_CHASSIS_POWER_EN
#define CHASSIS_POWER_LIMIT               G_CHASSIS_POWER_LIMIT
#define CHASSIS_POWER_ADD                 G_CHASSIS_POWER_ADD
#define CHASSIS_POWER_START               G_CHASSIS_POWER_START

// PID
// 驱动轮速度PID
#define MOTOR_DRIVE_SPEED_PID_KP          G_MOTOR_DRIVE_SPEED_PID_KP
#define MOTOR_DRIVE_SPEED_PID_KI          G_MOTOR_DRIVE_SPEED_PID_KI
#define MOTOR_DRIVE_SPEED_PID_KD          G_MOTOR_DRIVE_SPEED_PID_KD
#define MOTOR_DRIVE_SPEED_PID_MAX_OUT     G_MOTOR_DRIVE_SPEED_PID_MAX_OUT
#define MOTOR_DRIVE_SPEED_PID_MAX_IOUT    G_MOTOR_DRIVE_SPEED_PID_MAX_IOUT
// 舵轮速度PID
#define MOTOR_RUDDER_SPEED_PID_KP         G_MOTOR_RUDDER_SPEED_PID_KP
#define MOTOR_RUDDER_SPEED_PID_KI         G_MOTOR_RUDDER_SPEED_PID_KI
#define MOTOR_RUDDER_SPEED_PID_KD         G_MOTOR_RUDDER_SPEED_PID_KD
#define MOTOR_RUDDER_SPEED_PID_MAX_OUT    G_MOTOR_RUDDER_SPEED_PID_MAX_OUT
#define MOTOR_RUDDER_SPEED_PID_MAX_IOUT   G_MOTOR_RUDDER_SPEED_PID_MAX_IOUT
// 舵轮角度PID
#define MOTOR_RUDDER_ANGLE_PID_KP         G_MOTOR_RUDDER_ANGLE_PID_KP
#define MOTOR_RUDDER_ANGLE_PID_KI         G_MOTOR_RUDDER_ANGLE_PID_KI
#define MOTOR_RUDDER_ANGLE_PID_KD         G_MOTOR_RUDDER_ANGLE_PID_KD
#define MOTOR_RUDDER_ANGLE_PID_MAX_OUT    G_MOTOR_RUDDER_ANGLE_PID_MAX_OUT
#define MOTOR_RUDDER_ANGLE_PID_MAX_IOUT   G_MOTOR_RUDDER_ANGLE_PID_MAX_IOUT

// 底盘旋转角度PID
#define CHASSIS_FOLLOW_ANGLE_PID_KP       G_CHASSIS_FOLLOW_ANGLE_PID_KP
#define CHASSIS_FOLLOW_ANGLE_PID_KI       G_CHASSIS_FOLLOW_ANGLE_PID_KI
#define CHASSIS_FOLLOW_ANGLE_PID_KD       G_CHASSIS_FOLLOW_ANGLE_PID_KD
#define CHASSIS_FOLLOW_ANGLE_PID_MAX_OUT  G_CHASSIS_FOLLOW_ANGLE_PID_MAX_OUT
#define CHASSIS_FOLLOW_ANGLE_PID_MAX_IOUT G_CHASSIS_FOLLOW_ANGLE_PID_MAX_IOUT

// 将云台枪口朝向正前方（正X轴），记录编码器的值
#define MOTOR_YAW_OFFSET_ECD              G_MOTOR_YAW_OFFSET_ECD
// 将电机放在轮子外侧，朝向正前方（正X轴），记录编码器的值
#define MOTOR_RUDDER_OFFSET_ECD_1         G_MOTOR_RUDDER_OFFSET_ECD_1
#define MOTOR_RUDDER_OFFSET_ECD_2         G_MOTOR_RUDDER_OFFSET_ECD_2
#define MOTOR_RUDDER_OFFSET_ECD_3         G_MOTOR_RUDDER_OFFSET_ECD_3
#define MOTOR_RUDDER_OFFSET_ECD_4         G_MOTOR_RUDDER_OFFSET_ECD_4

/*车的基本信息*/
// 底盘重心修正
#define WHEEL_CORRECT                     G_WHEEL_CORRECT
// 轮距
#define CHASSIS_WHEEL_X                   G_CHASSIS_WHEEL_X
// 轴距
#define CHASSIS_WHEEL_Y                   G_CHASSIS_WHEEL_Y
// 驱动轮半径（M）
#define DRIVE_WHEEL_RADIUS                G_DRIVE_WHEEL_RADIUS

/***********************************接口数据声明**************************************/


// 外部传入的接口函数
typedef struct {
    int8_t moveForwaordBackFlag;
    int8_t moveRightLeftFlag;
    int8_t moveGyroFlag;
    float VXValue;
    float VYValue;
    float WZValue;
} control_remoteData_t;

typedef struct {
    float DriveRealSpeed[4];  // 读回来的速度
    float RudderRealAngle[4]; // 读回来的机械角度
    float RudderRealSpeed[4]; // 读回来的速度
    float YawRealAngle;
    float YawRealSpeed; // 读回来的速度

    float DriveTargetSpeed[4]; // 目标速度
    int16_t DriveOutCurrent[4];
    float RudderTargetSpeed[4]; // 目标速度
    float RudderTargetAngle[4]; // 目标角度

    int16_t RudderOutCurrent[4];
    float YawTargetAngle;
    uint32_t YawOffsetEcd;       // 标定编码值
    uint32_t RudderOffsetEcd[4]; // 标定编码值
} control_motorData_t;

// 左手系, X↑，Y→
typedef struct {

    float Speed_Z; // 绕Z轴的速度
    float Angle_Y; // 绕Y轴的角度，上坡为正
    float Angle_X; // 绕X轴的角度，

} control_imuData_t;


typedef enum {
    CHASSIS_ZERO_FORCE,    // 底盘没有力,可以推动
    CHASSIS_NOMOVE,        // 底盘有电
    CHASSIS_NO_FOLLOW_YAW, // 底盘有旋转速度控制
    CHASSIS_FOLLOW_YAW,    // 底盘会跟随云台相对角度
    CHASSIS_GYRO,          // 底盘小陀螺
} chassis_mode_e;

typedef enum {
    CHASSIS_FAIL,       // 底盘平地
    CHASSIS_SLOPE_UP,   // 底盘上坡
    CHASSIS_SLOPE_DOWN, // 底盘下坡
    CHASSIS_SLOPE_ROLL  // 底盘横滚
} chassis_pose_e;

typedef enum {
    MOVE_STOP,         // 这个方向速度为零
    MOVE_ACCEL_POS,    // 底盘移动加速
    MOVE_GO_POS,       // 底盘移动运动
    MOVE_REDUCE_POS,   // 底盘移动减速 正方向
    MOVE_REVERSAL_POS, // 底盘正方向进反向刹车
    MOVE_ACCEL_NEG,    // 底盘移动加速
    MOVE_GO_NEG,       // 底盘移动运动
    MOVE_REDUCE_NEG,   // 底盘移动减速 负方向
    MOVE_REVERSAL_NEG,
} chassis_DIRState_e;

typedef enum {
    // 通过真实速度判断

    CHASSIS_MOVE_STOP,      // 底盘不动
    CHASSIS_MOVE_onlyFront, // 底盘向前移动
    CHASSIS_MOVE_onlyBack,  // 底盘向后移动
    CHASSIS_MOVE_onlyLeft,  // 底盘向左移动
    CHASSIS_MOVE_onlyRight, // 底盘右前移动

    CHASSIS_MOVE_FrontRight,
    CHASSIS_MOVE_FrontLeft,
    CHASSIS_MOVE_BackRight,
    CHASSIS_MOVE_BackLeft,

    CHASSIS_GYRO_STOP,
    CHASSIS_GYRO_onlyFront, // 底盘向前移动
    CHASSIS_GYRO_onlyBack,  // 底盘向后移动
    CHASSIS_GYRO_onlyLeft,  // 底盘向左移动
    CHASSIS_GYRO_onlyRight, // 底盘右前移动

    CHASSIS_GYRO_FrontRight,
    CHASSIS_GYRO_FrontLeft,
    CHASSIS_GYRO_BackRight,
    CHASSIS_GYRO_BackLeft,
} chassis_moveState_e;

typedef struct {
    chassis_mode_e moveMode;
    chassis_moveState_e moveState;
    chassis_pose_e movePose;
    chassis_DIRState_e moveFrontBack;
    chassis_DIRState_e moveRightLeft;
    uint8_t powerLimit;
} chassisState_t;

typedef struct {
    int8_t addSpeedEnFlag;
    int8_t reduceSpeedEnFlag;
    ramp_function_source_t Ramp;
    float target_add;
    float target_reduce;
    float target_Limit;
} speedControl_t;

typedef struct {
    int8_t powerLoopSwitch;
    PID_t powerLoopPID; // 功率环pid
    struct {
        int8_t powerRampEnFlag;
        ramp_function_source_t Ramp;
        uint16_t PowerRamp_start;
        uint16_t PowerRamp_Limit;
        uint16_t PowerRamp_add;
        uint16_t PowerRamp_set;
    } PowerRamp;

    uint16_t realPower_int;
    uint16_t fixPower;
    uint16_t targetPower_out;
} PowerControl_t;

typedef struct {
    uint8_t brakeFlag;
    float brakeSpeed;
    uint8_t speedMatchSwitch;
    uint8_t gyroAngleFixSwitch;
    uint8_t gravityfeedforwardSwitch;
} functionControl_t;

typedef struct {
    PID_t motorDriveSpeedPID[4];  // 底盘电机速度pid
    PID_t motorRudderSpeedPID[4]; // 底盘电机速度pid
    PID_t motorRudderAnglePID[4]; // 底盘电机角度pid
    PID_t chassisFollowAnglePID;  // 底盘跟随角度pid
    PID_t chassisGyroAngleFixPID;


    speedControl_t speedControl_VX;
    speedControl_t speedControl_VY;
    speedControl_t speedControl_WZ;

    functionControl_t functionControl;
    PowerControl_t PowerControl;

    float targetVX;
    float targetVY;
    float targetWZ;

    float realVX;
    float realVY;
    float realWZ;

    float realMoveDirection;

    float VXValueSet;
    float VYValueSet;
    float WZValueSet;
} controlData_t;

typedef struct {

    control_remoteData_t control_remoteData;
    control_motorData_t control_motorData;
    control_imuData_t control_imuData;
    chassisState_t chassisState;
    controlData_t controlData;
	
	struct {
		float vx;
		float vy;
		float wz;
	}pcCmd;

} chassis_controlData_t;

/***********************************接口函数声明**************************************/
void chassis_control_init(chassis_controlData_t* chassis_controlData);
void chassis_rudder_control(chassis_controlData_t* chassis_controlData);
void chassis_omni_control(chassis_controlData_t* chassis_controlData);
/*************************************************************************************/



#endif // __CHASSIS_CONTROL_H
