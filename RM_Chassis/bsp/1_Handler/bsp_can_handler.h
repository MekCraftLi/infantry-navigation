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
#include "Freertos.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"




/************************************宏定义*******************************************/



/***********************************接口数据声明**************************************/
typedef union {
    float fire_speed_value;
    uint8_t fire_speed_tx[4];
} fire_speed_t;
/* CAN send and receive ID */
typedef enum {
    M3508_ID_1         = 0x201, // 0X200+电调ID  前右
    M3508_ID_2         = 0x202, // 前左
    M3508_ID_3         = 0x203, // 后左
    M3508_ID_4         = 0x204, // 后右
    M6020_ID_1         = 0x205, // 0X204 + 电调ID
    M6020_ID_2         = 0x206,
    M6020_ID_3         = 0x207,
    M6020_ID_4         = 0x208,
    M6020_ID_5         = 0x209,
    POWER_ID           = 0x212,
    ReadFlag_ID        = 0x220,
    ReadRemote_ID      = 0x221,
    SendRobot_ID       = 0x230,
    SendSpeed_ID       = 0X240,
    SendChassisData_ID = 0x241,
    ReadPoint_ID       = 0x555,
    /*************LJH**********/
    SendTime_ID        = 0X250,
    /*************LJH**********/
	
	Test_ID = 0x111,
} can_id_t;

typedef struct {
    CAN_HandleTypeDef* hcan;
    uint32_t id;
    uint32_t id_type;
    uint8_t Txbuffer[8];
} can_TxMess_t;

typedef struct {
    float current;
    float voltage;
    float power;
    float energy;
} ChassisPowerTypeDef;

typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} can_check_t;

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


/// @brief 底盘数据上传结构体

typedef __packed struct {	
    __packed int16_t wz;            // 底盘转速
    __packed uint8_t chassisMode; // 底盘模式
	__packed int16_t speedX;
	__packed int16_t speedY;
} ChassisDataTypeDef;

typedef struct {
    // 此线程是否初始化的标志位
    uint8_t initFlag;

    // 堆栈内存历史最小值
    UBaseType_t RAM_txThread;
    UBaseType_t RAM_rxThread;
    // 任务运行的时间
    float runTime_txThread;
    float runTime_rxThread;
    // 此线程用到的全局变量
    can_check_t g_check[2];

    GimbalFlagTypeDef gimbalFlag;
	
	struct {
		float vx;
		float vy;
		float wz;
	} pcCmd;

    DJIMotors_measure_t g_M3508s[4];
    DJIMotors_measure_t g_M6020s[5];
    ChassisPowerTypeDef chassisPower;
    // 此线程的线程锁
    QueueHandle_t lock;

    // 此线程所用消息队列
    QueueHandle_t txQueueHandle;
    QueueHandle_t rxQueueHandle;
    QueueHandle_t can2RemoteQueueHandle;
    uint32_t rxQueneLen_wait;
    uint32_t rxQueneLen_idle;
    uint32_t txQueneLen_wait;
    uint32_t txQueneLen_idle;
    // 此线程的任务句柄
    TaskHandle_t txThreadHandle;
    TaskHandle_t rxThreadHandle;
    // 此线程的子线程的任务句柄

} bsp_can_handler_t;

extern bsp_can_handler_t can_handler;
/***********************************接口函数声明**************************************/

extern int8_t bsp_can_handler_init(void);
extern int8_t bsp_can_handler_CAN1_setM6020sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);
extern int8_t bsp_can_handler_CAN2_setM6020sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);
extern int8_t bsp_can_handler_CAN1_setM3508sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);
extern int8_t bsp_can_handler_CAN2_setM3508sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);

extern void bsp_can_handler_onlineCheck(void);

extern int8_t bsp_can_handler_CAN2_SendShoot(uint16_t shootHeatLimit, uint16_t shootHeat, uint16_t shootCool,
                                      uint8_t small_big_FU, uint8_t shootEnFlag,uint8_t robotID); 
extern int8_t bsp_can_handler_CAN2_SendFireSpeed(float fire_speed, uint8_t shoot_fre);
extern void bsp_can_handler_CAN2_SendChassisData(float wz, uint8_t chassisMode, float speedX, float speedY);
/*************************************************************************************/



#endif // __BSP_CAN_HANDLER_H
