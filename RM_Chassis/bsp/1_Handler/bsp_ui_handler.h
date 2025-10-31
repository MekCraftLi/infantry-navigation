/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_ui_handler.h
** @author:             Li JiaHao Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li JiaHao Li WenHao
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/
#ifndef __BSP_UI_HANDLER_H
#define __BSP_UI_HANDLER_H

/************************************头文件*******************************************/
#include "USART/bsp_usart_driver.h"
#include "referee/bsp_ui_driver.h"
#include "Freertos.h"
#include "queue.h"
#include "task.h"
#include "semphr.h"
#include "cmsis_os.h"
/************************************宏定义*******************************************/
#define PC_BIT              (1 << 1)
#define SUPER_BIT           (1 << 2)
#define GYRO_BIT            (1 << 3)
#define FIRE_BIT            (1 << 4)
#define CAP_EN_BIT          (1 << 5)
#define CAP_ERR_BIT         (1 << 6)
#define TRIGGER_BIT         (1 << 7)
#define BLOCK_BIT           (1 << 8)
#define CONTACT_BIT         (1 << 9)
#define REMOTE_OFFLINE_BIT  (1 << 10)
#define CAP_OFFLINE_BIT     (1 << 11)
#define REFEREE_OFFLINE_BIT (1 << 12)
#define MOTOR_OFFLINE_BIT   (1 << 13)
#define CAN_OFFLINE_BIT     (1 << 14)

/***********************************接口数据声明**************************************/


// 用于多机通信的参数传递
typedef struct {
    uint16_t robot_cmd_id;
    uint16_t remainBullet;
} uiFriendlyForceBulletNum_t;

// 用来传参的结构体
// bsp_referee_driver.h中存在一样的结构体，用来直接传递参数
typedef struct {
    uint8_t* robot_id;
    uint8_t* PC_flag;
    uint8_t* cap_super_flag;
    uint8_t* gyro_flag;
    uint8_t* firc_flag;
    uint8_t* trigger_flag;
    uint8_t* cap_en_flag;
    uint8_t* cap_err_flag;
} UI_Flag_t;

typedef struct {
    uint8_t* robot_id;
    float* vx;
    float* wz;
    float* cap_vol;
    float* yawAngle;
    uint8_t multiCommuniFlag;
    uiFriendlyForceBulletNum_t* friendlyForceBulletNum[5];
    uint16_t selfCmdID;
} UI_Data_t;



typedef struct {
    // 此线程是否初始化的标志位
    uint8_t initFlag;
    // 堆栈内存历史最小值
    UBaseType_t RAM_txThread;
    // 任务运行的时间
    float runTime_txThread;
    // 此线程用到的全局变量
    ui_TXMessage_t g_TXMessage;

    // 此线程所用消息队列
    QueueHandle_t txQueueHandle;
    uint32_t txQueneLen_idle;
    uint32_t txQueneLen_wait;
    // 此线程的任务句柄
    TaskHandle_t txThreadHandle;

    // 此线程的子线程的任务句柄

    // 此线程的函数接口
    int8_t (*pf_init)(void);
    void (*pf_drawInit)(uint8_t robot_id, uint16_t);
    void (*pf_ByFlag)(uint8_t robot_id, uint8_t PC_Flag, uint8_t super_Flag, uint8_t gyro_Flag, uint8_t fire_Flag,
                      uint8_t trigger_Flag, uint8_t capEn_Flag, uint8_t capErr_Flag, uint8_t block_Flag,
                      uint8_t contact_Flag, uint8_t remote_offline_Flag, uint8_t cap_offline_Flag,
                      uint8_t referee_offline_Flag, uint8_t can_offline_Flag, uint8_t motor_offline_Flag,
                      uint16_t heroBullet, uint16_t rudderBullet, uint16_t balanceBullet, uint16_t omniBullet);
    void (*pf_ByFrequency)(uint16_t robot_id, uint16_t cap_vol, uint8_t gyro_flag, uint8_t diagon_flag,
                           uint8_t contactFlag, uint16_t enemyHP, uint8_t cap_limit_flag, uint8_t cap_err_flag,
                           float relativeAngle, uint16_t selfBullet);
} bsp_ui_handler_t;

typedef enum { HERO_ID = 0x201, UAV, HELM_INFANTRY, BALANCE_INFANTRY, OMNI_INFANTRY } Robot_ID;


/***********************************接口函数声明**************************************/
extern bsp_ui_handler_t ui_handler;
extern void share_bulletRemain(uint8_t robot_id, uint16_t bulletRemain);
/*************************************************************************************/

#endif // __BSP_UI_HANDLER_H
