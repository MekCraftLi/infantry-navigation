/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_pc_handler.c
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
#include "bsp_dwt.h"
#include "bsp_pc_handler.h"
#include "init.h"
#include "protocol.h"
#include "usbd_cdc_if.h"


/************************************宏定义*******************************************/

#define PC_TASK_PRIO_TX           osPriorityAboveNormal // 优先级
#define PC_STK_SIZE_TX            512                   // 任务堆栈大小
#define PC_TASK_PRIO_RX           osPriorityAboveNormal      // 优先级
#define PC_STK_SIZE_RX            512                   // 任务堆栈大小

/***********************************数据声明******************************************/
static pc_rx_array_t pc_rxbuf1;
static pc_rx_array_t pc_rxbuf2;
static uint32_t DWT_CNT_txThread;
static uint32_t DWT_CNT_rxThread;
/***********************************函数声明******************************************/

/***********************************全局变量******************************************/
uint8_t debug_fireTime = 0;
/***********************************函数定义******************************************/

/*******************************用户数据定义************************************/
static void pc_txThread(void* argument);
static void pc_rxThread(void* argument);
static int8_t bsp_pc_driver_callback(uint8_t* pData);
#if USB_MODE
static int8_t bsp_pc_driver_usbInit(void);
static int8_t bsp_pc_driver_usbDeInit(void);
static int8_t bsp_pc_driver_usbWtire(uint8_t* pData, uint16_t size);
int8_t bsp_pc_hanlder_IRQHandler(uint8_t* pdata, uint32_t size);
#else
static int8_t bsp_pc_driver_usartInit(void);
static int8_t bsp_pc_driver_usartDeInit(void);
static int8_t bsp_pc_driver_usartWtire(uint8_t* pData, uint16_t size);
int8_t bsp_pc_hanlder_IRQHandler(void);
#endif // USB_MODE

int8_t pc_handler_init(void);
void bsp_pc_handler_onlineCheck(void);
/***********************************接口赋值************************************/
static bsp_pc_driver_t pcDriver;

#if USB_MODE
static bsp_usb_driver_t pcUsbDriver;
#else
static bsp_usart_driver_t pcUsartDriver;
#endif // USB_MODE

bsp_pc_handler_t pc_handler = {
    .huartx         = &huart1,
    .initFlag       = false,
    .txQueueHandle  = NULL,
    .rxQueueHandle  = NULL,
    .txThreadHandle = NULL,
    .rxThreadHandle = NULL,
};
/*******************************************************************************/

int8_t pc_handler_init(void) {
    if (false != pc_handler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */

    /* 2,Init  queue                            */
    pc_handler.txQueueHandle = xQueueCreate(1, sizeof(pc_tx_array_t));
    pc_handler.rxQueueHandle = xQueueCreate(1, sizeof(pc_rx_array_t));

    if (!pc_handler.txQueueHandle || !pc_handler.rxQueueHandle) {
        // can't create handler_queue

        return 0;
    }

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)pc_txThread, "pc_txThreadhandle", PC_STK_SIZE_TX, &pc_handler,
                              PC_TASK_PRIO_TX, &pc_handler.txThreadHandle) ||
        pdPASS != xTaskCreate((TaskFunction_t)pc_rxThread, "pc_rxThreadhandle", PC_STK_SIZE_RX, &pc_handler,
                              PC_TASK_PRIO_RX, &pc_handler.rxThreadHandle)) {

        vQueueDelete(pc_handler.txQueueHandle);
        vQueueDelete(pc_handler.rxQueueHandle);
        return 0;
    }

    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
#if USB_MODE
    bsp_usb_driver_init(&pcUsbDriver, bsp_pc_driver_callback);
#else
    bsp_usart_driver_init(&pcUsartDriver, bsp_pc_driver_callback);
#endif // USB_MODE
    // 5,2 bsp_pc_drice
    bsp_pc_driver_init(&pcDriver,
#if USB_MODE
                       bsp_pc_driver_usbInit, bsp_pc_driver_usbDeInit, bsp_pc_driver_usbWtire,
#else
                       bsp_pc_driver_usartInit, bsp_pc_driver_usartDeInit, bsp_pc_driver_usartWtire,
#endif // USB_MODE
                       append_crc8_check_sum, append_crc16_check_sum, verify_crc16_check_sum);
    pc_handler.initFlag = true;
    return 0;
}

int8_t bsp_pc_handler_send(float realYawAngle, float realPitchAngle, PCState_e PC_state,
                           uint8_t enFlag, uint8_t enemyColor, uint8_t  singleBulletDelay, uint8_t stopLog, float speed, float direction) 
{
    if (pc_handler.initFlag == false) {

        // 打印

        // return NRF_ERROR_INVALID_STATE;
    }

    if (pc_handler.txQueueHandle != NULL) {

        pcDriver.pf_write(&pcDriver, &pc_handler.pc_txMess, realYawAngle, realPitchAngle, PC_state,
                          enFlag, enemyColor, singleBulletDelay, stopLog, speed, direction);
    }

    return 0;
}

static void pc_txThread(void* argument) {
    BaseType_t xResult        = {0};
    pc_tx_array_t pc_txMess;

    while (1) {
        // 打印（pc_txThread working）

        // 挂起多少秒

        // 1.喂狗

        // 2.获取消息队列
        xResult = xQueueReceive(pc_handler.txQueueHandle, &pc_txMess,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {

            // 3.发送消息
#if USB_MODE
            pcUsbDriver.pf_write(pc_txMess, sizeof(pc_txMess));
#else
            pcUsartDriver.pf_write_DMA (pc_handler.huartx, pc_txMess, sizeof(pc_txMess));
					 // pcUsartDriver.pf_write (pc_handler.huartx, pc_txMess, sizeof(pc_txMess));
#endif // USB_MODE

            pc_handler.runTime_txThread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        }
    }
}

static void pc_rxThread(void* argument) {
    BaseType_t xResult        = {0};

    pc_rx_array_t pc_rxArray = {0};

    while (1) {

        // 获取消息队列
        xResult = xQueueReceive(pc_handler.rxQueueHandle, &pc_rxArray,portMAX_DELAY); // 挂起
        if (pdPASS == xResult) {
            // 对消息进行处理
             uint8_t flag =   pcDriver.pf_read(&pcDriver, pc_rxArray, &pc_handler.pc_rxMess);
							    // 帧率统计，数据更新标志位

				if(flag == 1){
					pc_handler.runTime_rxThread = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
					pc_handler.pc_check.InfoUpdateFrame++;
					pc_handler.pc_check.InfoUpdateFlag = 1;
				}
	
        }

    }
}

#if USB_MODE
int8_t bsp_pc_driver_usbInit(void) {
    pcUsbDriver.pf_readInit();
    return 0;
}

int8_t bsp_pc_driver_usbDeInit(void) { return 0; }

int8_t bsp_pc_driver_usbWtire(uint8_t* pData, uint16_t size) {
    if (pdPASS != xQueueSend(pc_handler.txQueueHandle, (void*)pData, (TickType_t)0)) {

        //  ret = NRF_ERROR_RESOURCES;
    }

    return 0;
}

int8_t bsp_pc_hanlder_IRQHandler(uint8_t* pData, uint32_t size) {
    memcpy(pc_rxbuf, pData, size);
    if (size == PC_RX_BUFFER) {

        pcUsbDriver.pf_IRQHandler(&pcUsbDriver, pc_rxbuf, PC_RX_BUFFER);
        return 0;
    } else {
        pcUsbDriver.pf_IRQHandler(&pcUsbDriver, pc_rxbuf, size);
        return -1;
    }
}

#else

int8_t bsp_pc_driver_usartInit(void) {
#if 0
    pcUsartDriver.pf_readInit(pc_handler.huartx, pc_rxbuf, PC_RX_BUFFER);
#else
		pcUsartDriver.pf_readDoubleInit(pc_handler.huartx, pc_rxbuf1, pc_rxbuf2, PC_RX_BUFFER);
#endif
    return 0;
}

int8_t bsp_pc_driver_usartDeInit(void) { return 0; }

int8_t bsp_pc_driver_usartWtire(uint8_t* pData, uint16_t size) {
    if (pdPASS != xQueueOverwrite(pc_handler.txQueueHandle, (void*)pData)) {

        //  ret = NRF_ERROR_RESOURCES;
    }

    return 0;
}
int8_t bsp_pc_hanlder_IRQHandler(void) {
    pcUsartDriver.pf_doubleIRQHandler(&pcUsartDriver, pc_handler.huartx, pc_rxbuf1, pc_rxbuf2,  PC_RX_BUFFER);
    return 0;
}

#endif // USB_MODE

int8_t bsp_pc_driver_callback(uint8_t* pData) {
    if (pc_handler.initFlag == false) {
        // 打印

        return 0;
    }
    if (pc_handler.rxQueueHandle != NULL) {
        if (pdPASS != xQueueOverwriteFromISR(pc_handler.rxQueueHandle, (void*)pData, 0)) {

            return 0;
        }
    }

    return 1;
}

void bsp_pc_handler_onlineCheck(void) {
	
    if (pc_handler.pc_check.InfoUpdateFrame < 1) {
        pc_handler.pc_check.OffLineFlag = 1;
    } else {
        pc_handler.pc_check.OffLineFlag = 0;
    }

    pc_handler.pc_check.InfoUpdateFrame = 0;
		
}

