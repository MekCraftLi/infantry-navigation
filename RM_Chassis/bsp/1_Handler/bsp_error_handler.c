/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_sound_handler.c
** @author:             Li WenHao
** @date:               2024-07-11
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-11
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/



/************************************头文件*******************************************/
#include "bsp_error_handler.h"

/************************************宏定义*******************************************/

#define ERROR_TASK_PRIO         osPriorityNormal // 优先级
#define ERROR_STK_SIZE          256                   // 任务堆栈大小

/***********************************数据声明******************************************/



/***********************************函数声明******************************************/
int8_t bsp_error_handler_init(void );
void bsp_sound_handler_B(uint8_t soundNum ,uint32_t soundtimeMS);
void bsp_sound_handler_D(uint8_t soundNum ,uint32_t soundtimeMS);

/***********************************全局变量******************************************/
bsp_error_handler_t errorHandler = {
    .pf_init =   bsp_error_handler_init,

};

/***********************************函数定义******************************************/

void error_Thread(void * argument) {
    /*任务计时*/
  osDelay(5000);
	BaseType_t xResult;
  while (1) 
	{
		uint32_t errorFlag = 0;
		  xResult = xTaskNotifyWait(
            /*新的值将覆盖旧值，因此在等待新的通知值之前无需清除任何位。*/
            0,
            /*未来的值将覆盖现有值，因此在退出xTaskNotifyWait()之前无需清除任何位。*/
            ULONG_MAX,
            &errorFlag,
            portMAX_DELAY);
			
		if(pdTRUE == xResult){
			for(int i = 0; i < errorFlagNum; i++){
				if((errorFlag >> i) &((uint32_t)0X01))
				{
					 bsp_sound_handler_B(i+1, 500);
           bsp_sound_handler_D(1, 500);
					 osDelay(1000);
				}
			}

//        if (*check_userData.p_cap_superFlag == 1) {
//            soundHandler.pf_soundD(1, 500);
//        }
		}
		
				osDelay(5000);
    }
}



int8_t bsp_error_handler_init(void ) {
    if (false != errorHandler.initFlag) {
        return 0;
    }
    /* 1,Init  mutex                            */
		
    /* 2,Init  queue                            */

    /* Init  Semaphore                           */
    if (pdPASS != xTaskCreate((TaskFunction_t)error_Thread, "error_Thread", ERROR_STK_SIZE, NULL,
                              ERROR_TASK_PRIO,&errorHandler.ThreadHandle)) {
       
        return 0;
    }

    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
     buzzerDriver.pf_init();
    // 5,2 bsp_cap_drice

    errorHandler.initFlag = true;
    return 0;
}



void bsp_sound_handler_B(uint8_t soundNum ,uint32_t soundtimeMS)
{
  while(soundNum--){
      buzzerDriver.pf_on(1,30000); //10000
      osDelay(soundtimeMS);
      buzzerDriver.pf_off();
		 osDelay(soundtimeMS);
  }
}
void bsp_sound_handler_D(uint8_t soundNum ,uint32_t soundtimeMS)
{
   while(soundNum--){  
      buzzerDriver.pf_on(4,10000);
      osDelay(soundtimeMS);
      buzzerDriver.pf_off();
		  osDelay(soundtimeMS);
   }
}
