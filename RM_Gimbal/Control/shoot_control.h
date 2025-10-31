/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               shoot_control.h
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
#ifndef __SHOOT_CONTROL_H
#define __SHOOT_CONTROL_H

/************************************头文件*******************************************/
#include "arm_math.h"
#include "controller.h"
#include "init.h"
#include "stdio.h"


/************************************宏定义*******************************************/
// 与拨弹相关的角度
#define PI_ONE                     3.141592653589793f
#define PI_FOUR                    0.78539816339744830961566084581988f
#define PI_FIVE                    0.62831853f
#define PI_EIGHT                   0.3926990f
#define SHOOT_ADJUST_ANGLE         PI_FOUR / 3
// 校准后的减速比
#define REDUCTION_RATIO            36.0f
// 编码器值转换为弧度的系数
#define MOTOR_ECD_TO_ANGLE         0.0007669903939f

// 电机rmp 变化成 旋转速度的比例
#define MOTOR_RPM_TO_SPEED         0.00290888208665721596f

//****************************调整值***********************************//
// 摩擦轮速度
#define BULLET_SPEED_SET           G_BULLET_SPEED_SET
#define SHOOT_FIRE_SPEED           G_SHOOT_FIRE_SPEED
// 拨弹速度
#define SHOOT_ADJUST_SPEED         5.0f

#define SHOOT_TRIGGER_SPEED   12.0f // 16


#define FRIC_DEADBAND              0.2

// 热量限制余量
#define SHOOT_HEAT_REMAIN_VALUE    10
/***********************************接口数据声明**************************************/
typedef enum {
    zoreForceMode,
    shootEnMode_PC,
	shootEnMode_IMU,
} shoot_mode_e;

typedef enum {
    SHOOT_STOP,            // 发射停止
    SHOOT_READY_FRIC,      // 等待摩擦轮
    SHOOT_READY_SHOOT,     // 发射等待
    SHOOT_SINGLE_BULLET,   // 单发
    SHOOT_CONTINUE_BULLET, // 连发
    SHOOT_DONE,            // 射击完成
    SHOOT_BLOCK,           // 射击堵转
	SHOOT_ADJUST,
} shoot_state_e;

typedef enum {
    defaultEvent, // 默认通过EVENT判断
    shoot_no_event,

    remote_poleUp_clickEvent,
    remote_keyQ_clickEvent,
    remote_keyFUNC_clickEvent,     //打开关闭摩擦轮
	remote_keyGame_startEvent,
    pc_fire_singleShoot_FU_event,
   	pc_remote_mouseLeft_clickEvent, //单发
    pc_fire_singleShoot_event,      //单发
  	pc_remote_mouseLeft_pressEvent,  //连发
  	pc_fire_countinueShoot_event,    //连发
	
    remote_poleDown_clickEvent,   //单发
    remote_keyREV_clickEvent, //单发
    remote_keyREV_longPressEvent, //连发
	 remote_poleDown_longPressEvent, //连发
    remote_mouseLeft_pressEvent, //连发
	remote_mouseLeft_clickEvent, // 单发
	
} shoot_events_e;



typedef struct {
    uint16_t shootHeatLimit;
    uint16_t shootHeat;
    uint16_t shootCoolingValue;
    float shootBulletRealSpeed;
	
} shoot_refereeData_interface_t;

typedef struct {
	
    float FireRealSpeed[2];
    float FireTargetSpeed;
	int16_t FricCurrentFdb[2];
    float FireOutCurrent[2];
    float TriggerRealSpeed;
    float TriggerTargetSpeed;
    float TriggerRealAngle;
    float TriggerTargetAngle;
    float TriggerOutCurrent;
	
} shoot_motorData_interface_t;

// 状态机上下文结构体
typedef struct {
    shoot_state_e current_state; // 当前状态（必须）
	shoot_state_e last_current_state;               // 上一次状态
    const void* table;           // 状态转移表指针（必须）
    int trans_count;             // 转移表条目数（必须）
    void* shoot_control;
  	 shoot_events_e event;          // 触发事件
    // void* user_data;              // 用户自定义数据（可选）
    // Timer timer;                  // 状态超时计时器（可选）
} StateMachine_t;

typedef struct {
	
    shoot_state_e cur_state;               // 当前状态
    shoot_events_e event;                  // 触发事件
    uint8_t (*condition)(StateMachine_t*); // 附加条件函数指针
    shoot_state_e next_state;              // 下一状态
    void (*action)(StateMachine_t*);       // 动作函数
	
} StateTransition_t;

typedef struct {
	
    uint8_t bulletSpeedControlSwitch;

    float BulletTargetSpeed;

    float bulletRealSpeed_last;
    float bulletRealSpeed;


    float BulletRealSpeed;

    float BulletSpeed_error;

    float motorFireTargetSpeed_last;
    float MotorFireTargetSpeed; // 方便调试
} bulletSpeedControl_t;

typedef struct {
	uint8_t singleBulletFlag;
	float singleBulletTime;
	uint8_t blockFlag;
	uint8_t SingleBulletDelay;
    float continueBulletTime;
	
}functionFlag_t;
typedef struct {
	float adjustEnterTime;
	float adjustTriggetCurrent;
	float adjustOverTime;
	shoot_events_e adjust_enter_event;
}adjust_control_t;

typedef struct {
	
	float bulletUsedNum;
	uint32_t bulletenNum;
	float TriggetEnterAngle;//第一次进入时的发弹数
	float lastTriggetAngle; 
	uint16_t rotateNum; 
	float coolTime;
	double coolButtetNum;
	uint32_t heatEndFlag;
	
}heat_control_t;


typedef struct {
    PID_t *TriggerAnglePID;
    PID_t *TriggerSpeedPID;
	
    PID_t motorFricSpeedPID[2];
	PID_t motorTriggerAnglePID_CON;
	PID_t motorTriggerSpeedPID_CON;
    PID_t motorTriggerAnglePID_SIGN;
    PID_t motorTriggerSpeedPID_SIGN;
	PID_t motorTriggerAnglePID_FU;
	PID_t motorTriggerSpeedPID_FU;
	
    StateMachine_t  StateMachine;
    bulletSpeedControl_t bulletSpeedControl;
	functionFlag_t functionFlag;
	adjust_control_t adjustControl;
	heat_control_t   heatControl;
} shoot_controlData_t;

typedef struct {
    shoot_mode_e shootMode;
    shoot_events_e event;
    shoot_refereeData_interface_t refereeData_interface;
    shoot_motorData_interface_t motorData_interface;
    shoot_controlData_t controlData;
	
} shoot_control_t;
/***********************************接口函数声明**************************************/
void shoot_control_init(shoot_control_t* shoot_controlData);
void shoot_control(shoot_control_t* shoot_controlData);
/*************************************************************************************/

#endif // __CHASSIS_CONTROL_H
