/**
 ***********************************************************************************************************************
 * @file           : Bsp-UserIntf-Handler.h
 * @brief          : UI任务处理线程
 * @author         : Li JiaHao, Li WenHao
 * @date           : 2025-03-17
 ***********************************************************************************************************************
 * @attention
 *
 * None
 *
 ***********************************************************************************************************************
 **/




/* Define to prevent recursive inclusion -----------------------------------------------------------------------------*/

#ifndef __BSP_USERINTF_HANDLER_H
#define __BSP_USERINTF_HANDLER_H




/*-------- includes --------------------------------------------------------------------------------------------------*/

#include "USART/bsp_usart_driver.h"
#include "referee/bsp_ui_driver.h"
#include "Freertos.h"
#include "queue.h"
#include "task.h"
#include "semphr.h"
#include "cmsis_os.h"



/*-------- typedef ---------------------------------------------------------------------------------------------------*/
typedef struct {
    // 此线程是否初始化的标志位
    uint8_t initFlag;
    // 堆栈内存历史最小值
    UBaseType_t RAM_txThread;
    UBaseType_t RAM_fastSendThread;
    // 任务运行的时间
    float runTime_txThread;
    float runTime_fastSendThread;
    // 此线程用到的全局变量
    ui_TXMessage_t g_TXMessage;
	
    // 此线程所用消息队列
    QueueHandle_t txQueueHandle;
    uint32_t txQueneLen_wait;
    uint32_t txQueneLen_idle;
    QueueHandle_t fastDrawQueueHandle;
    uint32_t fastDrawQueneLen_wait;
    uint32_t fastDrawQueneLen_idle;
    // 此线程的任务句柄
    TaskHandle_t txThreadHandle;
    TaskHandle_t fastDrawThreadHandle;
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
} bsp_fast_ui_handler_t;




typedef struct {
    uint16_t robot_id;
} InitParamTypeDef;


typedef struct {
    uint8_t robot_id;
    float angleRad;
    float LV;
    float TV;
    float capVol;
    float fireFlag;
    uint8_t capErr;
	uint8_t gyroState;
	uint8_t capState;
} UpdateParamTypeDef;


typedef bsp_fast_ui_handler_t BspUIHandlerTypedef;
typedef bsp_usart_driver_t BspUSARTDriverTypedef;
typedef bsp_ui_driver_t BspUIDriverTypedef;
typedef ui_tx_array_t UITxArrayTypedef;





/*-------- define ----------------------------------------------------------------------------------------------------*/





/*-------- macro -----------------------------------------------------------------------------------------------------*/





/*-------- variables -------------------------------------------------------------------------------------------------*/

extern BspUIHandlerTypedef uiHandler;




/*-------- function prototypes ---------------------------------------------------------------------------------------*/

int8_t bspUserIntfHandlerInit(void);

void streamlineUIInit(InitParamTypeDef* param);

void streamlineUIflash(UpdateParamTypeDef* param);




#endif /* __BSP_USERINTF_HANDLER_H */
