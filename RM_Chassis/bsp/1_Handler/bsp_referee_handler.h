/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_referee_handler.h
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
#ifndef __BSP_REFEREE_HANDLER_H
#define __BSP_REFEREE_HANDLER_H





/************************************头文件*******************************************/
#include "referee/bsp_referee_driver.h"
#include "USART/bsp_usart_driver.h"
#include "Freertos.h"
#include "queue.h"
#include "task.h"
#include "semphr.h"
#include "cmsis_os.h"
#include "event_groups.h" 

/************************************宏定义*******************************************/



/***********************************接口数据声明**************************************/
typedef struct {
	float	game_status_updateTime; //1HZ
	float game_robot_hp_updateTime;  //3HZ
  float robot_status_updateTime;  //10HZ
	float power_heat_data_updateTime; // 50HZ
  float hurt_data_updateTime;       //受伤后发送
	float shoot_data_updateTime;       // 发子弹后发送
  float bullet_remaining_updateTime; // 10HZ
	float	multi_communication_updateTime; // 30HZ
	
}referee_rxTime_t;

typedef struct {
		uint8_t InfoUpdateFlag;   //信息读取更新标志
    uint16_t InfoUpdateFrame; //帧率
    uint8_t OffLineFlag;      //设备离线标志
}referee_check_t;

typedef struct {
    //线程是否初始化的标志位
    uint8_t   initFlag;
	  //堆栈内存历史最小值
  float runTime_rxThread;
	referee_rxTime_t referee_rxTime;
    //用到的全局变量

    referee_RXMessage_t RXMessage;
		referee_check_t referee_check;
    uint32_t updateFlag;

    //所用消息队列
	  int fifo_free;
    //信号量
    EventGroupHandle_t     updateEventGroupHandle;
		SemaphoreHandle_t    rxSemaphoreHandle;
    //任务句柄
    TaskHandle_t   rxThreadHandle;
	
    //子线程的任务句柄
    int8_t (*pf_init)(void);
    int8_t (*pf_read)(void);
		void (*pf_check)(void);
		
} bsp_referee_handler_t;

extern bsp_referee_handler_t referee_handler;


/***********************************接口函数声明**************************************/



/*************************************************************************************/



#endif	 // __BSP_REFEREE_HANDLER_H 
