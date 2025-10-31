/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_pc_handler.h
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
                          下层文件：bsp_usart_driver.h
                                    bsp_pc_driver.h

                          线程A:将裁判系统的值发送给电容

                          线程B:不断接收电容的值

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
#ifndef __BSP_PC_HANDLER_H
#define __BSP_PC_HANDLER_H





/************************************头文件*******************************************/
#include "PC/bsp_pc_driver.h"
#include "USART/bsp_usart_driver.h"
#include "USB/bsp_usb_driver.h"
#include "Freertos.h"
#include "queue.h"
#include "task.h"
#include "semphr.h"
#include "cmsis_os.h"



/************************************宏定义*******************************************/




/***********************************接口数据声明**************************************/

typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} pc_check_t;

typedef struct {
    // 线程是否初始化的标志位
    uint8_t initFlag;
    // 通讯接口
    UART_HandleTypeDef* huartx;
    // 任务运行的时间
    float runTime_txThread;
    float runTime_rxThread;
    // 用到的全局变量
    pc_rx_data_t pc_rxMess;
    pc_tx_data_t pc_txMess;
	
    pc_check_t pc_check;

    // 所用消息队列
    QueueHandle_t txQueueHandle;
    QueueHandle_t rxQueueHandle;
    // 任务句柄
    TaskHandle_t txThreadHandle;
    TaskHandle_t rxThreadHandle;
    // 子线程的任务句柄

} bsp_pc_handler_t;

extern bsp_pc_handler_t pc_handler;

/***********************************接口函数声明**************************************/
int8_t pc_handler_init(void);

int8_t bsp_pc_handler_send(float realYawAngle, float realPitchAngle, PCState_e PC_state,
                           uint8_t enFlag, uint8_t enemyColor, uint8_t  rotate_delay, uint8_t stopLog, float speed, float direction) ;
#if USB_MODE
int8_t bsp_pc_hanlder_IRQHandler(uint8_t*, uint32_t);
#else
int8_t bsp_pc_hanlder_IRQHandler(void);
#endif
void bsp_pc_handler_onlineCheck(void);

/*************************************************************************************/


#endif // __BSP_pc_HANDLER_H
