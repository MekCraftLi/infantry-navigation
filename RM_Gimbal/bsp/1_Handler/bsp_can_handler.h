/******************************** Copyright (h)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_can_handler.h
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
#ifndef __BSP_CAN_HANDLER_H
#define __BSP_CAN_HANDLER_H





/************************************头文件*******************************************/
#include "CAN/bsp_can_driver.h"
#include "DJIMotor/bsp_DJIMotor_driver.h"
#include "DM4310/bsp_DM4310_driver.h"
#include "DR16/bsp_DR16_driver.h"
#include "Freertos.h"
#include "MCyberGear/bsp_CyberGear_driver.h"
#include "cmsis_os.h"
#include "init.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"



/************************************宏定义*******************************************/



/***********************************接口数据声明**************************************/

typedef union {
    float fire_speed_value;
    uint8_t fire_speed_rx[4];
} fire_speed_t;

/* CAN send and receive ID */
typedef enum {
    M4310_ID = 0x000,
#if GIMBAL == OMNI_GIMBAL_NEO
    M3508_ID_1 = 0x201,
    M3508_ID_2 = 0x202,
    M2006_ID_1 = 0x203, // 发弹电机
#elif GIMBAL == RUDDER_GIMBAL
    M3508_ID_1 = 0x201,
    M3508_ID_2 = 0x202,
    M2006_ID_1 = 0x207,

#endif // GIMBAL


    M6020_ID_1     = 0x209, // Y轴 0X204+ID
    SendFlag_ID    = 0x220,
    SendRemote_ID  = 0x221,
    ReadRobot_ID   = 0x230,
    ReadSpeed_ID   = 0X240,
    ChassisData_ID = 0x241,


} can_id_t;

typedef struct {
	 float Time_M3508;
	float Time_M2006;
 float Time_M4310;
 float Time_ReadRobot;
 float Time_ReadSpeed;
 float Time_M6020;
 float Time_ChassisData;
 float Time_CyberGear;
} can_Time_t;
typedef struct {
    CAN_HandleTypeDef* hcan;
    uint32_t id;
    uint32_t id_type;
    uint8_t Txbuffer[8];
} can_TxMess_t;

typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} can_check_t;

typedef struct {
    fire_speed_t fireSpeed;
    uint16_t heat_limit;
    uint16_t heat;
    uint16_t cooling_value;
  	uint8_t  big_small_FU;
    uint8_t color_flag;
	uint8_t shoot_fre;
  	uint8_t shoot_EnFlag;
} referee_rxMessage_t;


typedef __packed struct {
    __packed int16_t chassisWZ;
    __packed uint8_t chassisMode;
		__packed int16_t SpeedX;
		__packed int16_t SpeedY;
} ChassisDataTypeDef;

typedef __packed struct {
    __packed uint8_t identifyFlag : 1;
    __packed uint8_t pcOffline    : 1;
    __packed uint8_t turnFlag     : 1;
    __packed uint8_t shootState   : 3;
    __packed uint8_t pcState      : 2;
    __packed uint8_t can1Offline  : 1;
    __packed uint8_t pitchOffline : 1;
    __packed uint8_t yawOffline   : 1;
    __packed float pitchAngle;
} GimbalFlagTypeDef;

typedef struct {
    // 此线程是否初始化的标志位
    uint8_t initFlag;

    // 任务运行的时间
    float runTime_txThread;
    float runTime_rxThread;
	can_Time_t can_Time;
	
	UBaseType_t rxQueneLen_wait;
	UBaseType_t rxQueneLen_idle;
    // 此线程用到的全局变量
    can_check_t g_check[2];

    referee_rxMessage_t g_referee_rxMessage;
    DJIMotors_measure_t g_M3508s[2];
    DJIMotors_measure_t g_M2006;
    DJIMotors_measure_t g_M6020;
    ChassisDataTypeDef gChassisData;
    motor_t g_DM4310;
    MotorCyberGears_t g_CyberGear;


    // 此线程所用消息队列
    QueueHandle_t txQueueHandle;
    QueueHandle_t rxQueueHandle;
    // 此线程的任务句柄
    TaskHandle_t txThreadHandle;
    TaskHandle_t rxThreadHandle;
    // 此线程的子线程的任务句柄

} bsp_can_handler_t;

extern bsp_can_handler_t can_handler;
/***********************************接口函数声明**************************************/
int8_t can_handler_init(void);
int8_t bsp_can_handler_CAN2_setM6020sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);
int8_t bsp_can_handler_CAN1_setDJIMotorsCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);
int8_t bsp_can_handler_CAN2_SendFlag(uint8_t TurnFlag, uint8_t PC_state, uint8_t current_state, float pitchAngle,
                                     uint8_t identifyFlag, uint8_t pcOffline, uint8_t can1Offline, uint8_t pitchOffline,
                                     uint8_t yawOffline);
int8_t bsp_can_handler_CAN2_SendRemoteData(uint8_t remoteData[8]);
void bsp_can_handler_enquireDM4310(void);
void bspCanSendMotionCommand (float vx, float vy, float wz);
// 设定pitch轴角度
void bsp_can_handler_CAN1_setDM4310Position(float position);
void bsp_can_handler_onlineCheck(void);
void bsp_can_handler_CAN1_enableDM4310(void);
void bsp_can_handler_CAN1_disableDM4310(void);
void bsp_can_handler_CAN1_setDM4310MIT(float position, float speed, float kp, float kd, float torque);
void bsp_can_handler_CAN1_cleanDM4310Err(void);
int8_t bsp_can_handler_CAN1_setDJIMotorShootCurrent(int16_t fc1, int16_t fc2, int16_t bc);
void bsp_can_handler_PosSpdAndTorDM4310(float pos, float spd, float torque);


// 小米电机对外接口
void bspCANHandlerCAN1EnableCyberGear(void);
void bspCANHandlerCAN1DisableCyberGear(void);
uint8_t bspCANHandlerCAN1GetCyberGearState(void);
void bspCANHandlerCAN1SetCyberGearTorque(float torque);
void bspCANHandlerCAN1CyberGearMoveCtrl(float pos, float vel, float kp, float kd, float torque);
void bspCANHandlerCAN1CyberGearInit(void);
uint8_t bspCANHandlerCAN1IsCyberGearOffLine(void);
/*************************************************************************************/



#endif // __BSP_CAN_HANDLER_H
