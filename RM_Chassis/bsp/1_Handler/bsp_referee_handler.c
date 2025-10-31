/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_referee_handler.c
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
#include "bsp_referee_handler.h"
#include "init.h"
 

/************************************宏定义*******************************************/
#define referee_huart             &huart6
#define Referee_QueueMax          16
#define REFEREE_TASK_PRIO_RX			osPriorityAboveNormal       //优先级
#define REFEREE_STK_SIZE_RX		   	1024                       //任务堆栈大小

/***********************************数据声明******************************************/
static referee_rx_array_t referee_rxbuf[2];

static bsp_referee_driver_t bsp_referee_driver;
static bsp_usart_driver_t referee_usartDriver;
static uint32_t DWT_CNT_rxThread;

/***********************************函数声明******************************************/

int8_t bsp_referee_driver_callback(uint8_t* pData);
static int8_t bsp_referee_hanlder_IRQHandler(void);
int8_t bsp_referee_driver_usartInit(void);
int8_t bsp_referee_driver_usartDeInit(void);
static void referee_rxThread(void* argument);
int8_t bsp_referee_handler_init(void);
void bsp_referee_handler_onlineCheck(void);
void  bsp_referee_handler_getTime(uint32_t updateFlag,referee_rxTime_t *rxTime);

/***********************************全局变量******************************************/
bsp_referee_handler_t referee_handler = {
    .initFlag = false,
    .pf_init  = bsp_referee_handler_init,
    .pf_read  = bsp_referee_hanlder_IRQHandler,
    .pf_check = bsp_referee_handler_onlineCheck,
};
const osThreadAttr_t referee_rxThread_attributes = {
  .name = "referee_rxThread",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/***********************************函数定义******************************************/

int8_t bsp_referee_handler_init(void) {
    if (false != referee_handler.initFlag) {
        return 0;
    }
    /* 1,Init  mutex                            */
		
    /* 2,Init  queue                            */

    /* Init  Semaphore                           */
	//创建信号量
			referee_handler.rxSemaphoreHandle = xSemaphoreCreateBinary();
      referee_handler.updateEventGroupHandle = xEventGroupCreate();
    if (NULL == referee_handler.updateEventGroupHandle || NULL ==	referee_handler.rxSemaphoreHandle) {
        return 0;
    }
    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */

		if (pdPASS != xTaskCreate((TaskFunction_t)referee_rxThread,
																"referee_rxThreadhandle",
																REFEREE_STK_SIZE_RX,
																&referee_handler,
																REFEREE_TASK_PRIO_RX,
																&referee_handler.rxThreadHandle))
    {
			
        return 0;
			
    }
    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
    bsp_usart_driver_init(&referee_usartDriver, bsp_referee_driver_callback);
    // 5,2 bsp_cap_drice
    bsp_referee_driver_init(&bsp_referee_driver, bsp_referee_driver_usartInit,
                            bsp_referee_driver_usartDeInit);
		
		
		 referee_handler.RXMessage.robot_status.chassis_power_limit = POWER_LIMIT;
     referee_handler.RXMessage.power_heat_data.buffer_energy = BUFFER_ENERGY_LIMIT;
		
    referee_handler.initFlag = true;
    return 0;
}


static void referee_rxThread(void* argument)
{
	BaseType_t xResult ;
	
    while (1) {
        // 获取信号量
        xResult = xSemaphoreTake(referee_handler.rxSemaphoreHandle,portMAX_DELAY);

        // 帧率统计，数据更新标志位
        if (pdTRUE == xResult) 
				{
           referee_handler.updateFlag = bsp_referee_driver.pf_read(&referee_handler.RXMessage);		
					 bsp_referee_handler_getTime(referee_handler.updateFlag,&referee_handler.referee_rxTime);				
		   xEventGroupSetBits(referee_handler.updateEventGroupHandle,referee_handler.updateFlag);
           referee_handler.referee_check.InfoUpdateFrame++;
           referee_handler.referee_check.InfoUpdateFlag = 1;
					
           referee_handler.runTime_rxThread = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
					
        }
    }
}
int8_t bsp_referee_driver_callback(uint8_t* pData) {
	
    if (referee_handler.initFlag == false) {

        // 打印
        return 0;
    }
    if (referee_handler.rxSemaphoreHandle != NULL) {
        referee_handler.fifo_free = bsp_referee_driver.pf_fifo_put(pData);
        if (pdPASS == xSemaphoreGiveFromISR(referee_handler.rxSemaphoreHandle,0)){				;
            return 0;
        }
    }
    return 1;
}
int8_t bsp_referee_hanlder_IRQHandler(void) {
	
    referee_usartDriver.pf_doubleIRQHandler(&referee_usartDriver, referee_huart,
                                            referee_rxbuf[0], referee_rxbuf[1],
                                            Referee_RX_BUF_NUM);
    return 0;
}
int8_t bsp_referee_driver_usartInit(void) {
    referee_usartDriver.pf_readDoubleInit(referee_huart, referee_rxbuf[0],
                                          referee_rxbuf[1], Referee_RX_BUF_NUM);
    return 0;
}

int8_t bsp_referee_driver_usartDeInit(void) { return 0; }

void bsp_referee_handler_onlineCheck(void) {
    if (referee_handler.referee_check.InfoUpdateFrame < 1) {
        referee_handler.referee_check.OffLineFlag = 1;
    } else {
        referee_handler.referee_check.OffLineFlag = 0;
    }
    referee_handler.referee_check.InfoUpdateFrame = 0;
}
void  bsp_referee_handler_getTime(uint32_t updateFlag,referee_rxTime_t *rxTime)
{
			static uint32_t DWT_CNT_1 = 0;
			static uint32_t DWT_CNT_2 = 0;
			static uint32_t DWT_CNT_3 = 0;
			static uint32_t DWT_CNT_4 = 0;
			static uint32_t DWT_CNT_5 = 0;
			static uint32_t DWT_CNT_6 = 0;
		  static uint32_t DWT_CNT_7 = 0;
			static uint32_t DWT_CNT_8 = 0;
		if((updateFlag & (game_status_updateEvent)) != 0){
			rxTime->game_status_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_1);
			
		}
		if((updateFlag & (game_robot_hp_updateEvent)) != 0){
			rxTime->game_robot_hp_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_2);
		
		}
		if((updateFlag & ( robot_status_updateEvent)) != 0){
			rxTime->robot_status_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_3);
		
		}
		if((updateFlag & ( power_heat_data_updateEvent)) != 0){
			rxTime->power_heat_data_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_4);
		
		}
		if((updateFlag & (hurt_data_updateEvent)) != 0){
			rxTime->hurt_data_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_5);		
		
		}
		if((updateFlag & (shoot_data_updateEvent)) != 0){
			rxTime->shoot_data_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_6);	
		
		}
		if((updateFlag & (bullet_remaining_updateEvent)) != 0){
			rxTime->bullet_remaining_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_7);	
		
		}
		if((updateFlag & (multi_communication_updateEvent)) != 0){
			rxTime->multi_communication_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_8);	
		
		}
} 	
