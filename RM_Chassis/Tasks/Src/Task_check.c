/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               Task_check.c
** @author:
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:
** @date:               2024-07-13
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/



/************************************头文件*******************************************/
#include "Task_check.h"
#include "init.h"

/************************************宏定义*******************************************/

/***********************************数据声明******************************************/
volatile  uint32_t TimerCounts_50us;
check_SYSData_t check_SYSData;

/***********************************函数声明******************************************/
void getThreadCheck(check_SYSData_t *check_SYSData);

/***********************************全局变量******************************************/

/***********************************函数定义******************************************/

void WdgTask(void const* argument) {
    vTaskDelay(5000);
    while (1) {

        vTaskDelay(100);
    }
}

void checkTask(void const* argument) {
    osDelay(1000);
	  HAL_TIM_Base_Start_IT(&htim11);
	
    while (1) {
			  //高优先级对堵塞任务进行检查，防止堵塞
			
        /*1.调用检查函数对设备进行检查*/
        // remote
        remote_handler.pf_check();
        // cap
        cap_handler.pf_check();
        // referee
        referee_handler.pf_check();
        // can
        bsp_can_handler_onlineCheck();
        // chassis
        bsp_chassis_handler_onlineCheck();
         /*2.通过标志位判断哪个设备离线*/
 			 check_SYSData.errorFlag = 
			 ((uint32_t) remote_handler.remote_check.OffLineFlag << remoteOffLine)   |
		   ((uint32_t) chassisHandler.chassis_check.OffLineFlag << chassisOffLine) |
			 ((uint32_t) cap_handler.cap_check.OffLineFlag << capOffLine)            |
			 ((uint32_t) referee_handler.referee_check.OffLineFlag << refereeOffLine)|
			 ((uint32_t) can_handler.g_check[0].OffLineFlag << canOffLine_1)|
			 ((uint32_t) can_handler.g_check[1].OffLineFlag << canOffLine_2)|
			 #if CHASSIS== RUDDER_CHASSIS
		   ((uint32_t) (can_handler.g_M6020s[0].OffLineFlag | can_handler.g_M6020s[1].OffLineFlag
										| can_handler.g_M6020s[2].OffLineFlag |  can_handler.g_M6020s[3].OffLineFlag)<<	MotorRudderOffLine)|
				#endif						
			  ((uint32_t) (can_handler.g_M3508s[0].OffLineFlag | can_handler.g_M3508s[1].OffLineFlag
										| can_handler.g_M3508s[2].OffLineFlag |  can_handler.g_M3508s[3].OffLineFlag)<<	MotorDriveOffLine);
        xTaskNotify(errorHandler.ThreadHandle,check_SYSData.errorFlag,eSetValueWithOverwrite );
	
        /*4.系统检查*/
        getThreadCheck(&check_SYSData);
				
        osDelay(1000);
    }
}

TaskStatus_t StatusArray_1;

/*
typedef struct xTASK_STATUS
{
TaskHandle_t xHandle;//任务句柄
const char *pcTaskName;//任务名字
UBaseType_t xTaskNumber;//任务编号  typedef unsigned long UBaseType_t;
eTaskState eCurrentState;//当前任务状态,eTaskState是一个枚举类型
UBaseType_t uxCurrentPriority;//任务当前的优先级
UBaseType_t uxBasePriority;//任务基础优先级
uint32_t ulRunTimeCounter;//任务运行的总时间
StackType_t *pxStackBase;//堆栈基地址
uint16_t usStackHighWaterMark;//从任务创建以来任务堆栈剩余的最小大小，此值如果太小的话说//明堆栈有溢出的风险
} TaskStatus_t;
*/
//不影响线程，只用于监测
void getThreadCheck(check_SYSData_t *check_SYSData)
{
	  static uint32_t lastIdleTime = 0;
	  static uint32_t lsatTotalTime = 0;
    TaskStatus_t *StatusArray;
	  uint32_t SYS_TotalRunTime;

		check_SYSData->ThreadNum = uxTaskGetNumberOfTasks();        //获取系统任务数量(和uxTaskGetSystemState一样)
    StatusArray=pvPortMalloc(check_SYSData->ThreadNum * sizeof(TaskStatus_t));//申请内存
		 if(StatusArray != NULL)                    //内存申请成功
    {
       uxTaskGetSystemState((TaskStatus_t*     )StatusArray,                                    //任务信息存储数组
                                  (UBaseType_t        )check_SYSData->ThreadNum,                        //任务信息存储数组大小
                                  (uint32_t*        )&SYS_TotalRunTime);                //保存系统总的运行时间
			uint32_t Time_differ= SYS_TotalRunTime - lsatTotalTime;
	
			for(int i = 0; i < check_SYSData->ThreadNum; i++)
      {
						StatusArray_1 = StatusArray[i];
						if (StatusArray[i].xHandle == chassisHandler.chassisThreadHandle){	
							
					  	check_SYSData->SYS_RAM.chassis_RAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.chassis_CPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter / SYS_TotalRunTime);
							
						}else if (StatusArray[i].xHandle ==can_handler.rxThreadHandle){				
							
					  	check_SYSData->SYS_RAM.can_rxRAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.can_rxCPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter / SYS_TotalRunTime);
							
						}else if (StatusArray[i].xHandle == can_handler.txThreadHandle){		
							
					  check_SYSData->SYS_RAM.can_txRAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.can_txCPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter / SYS_TotalRunTime);
							
						}else if (StatusArray[i].xHandle == (remote_handler.rxThreadHandle)){		
							
					  	check_SYSData->SYS_RAM.remote_rxRAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.remote_rxCPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter / SYS_TotalRunTime);
							
						}else if (StatusArray[i].xHandle == (cap_handler.txThreadHandle)){			
							
					  	check_SYSData->SYS_RAM.cap_txRAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.cap_txCPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter /SYS_TotalRunTime);
							
						}else if (StatusArray[i].xHandle == (cap_handler.rxThreadHandle)){			
							
					  	check_SYSData->SYS_RAM.cap_rxRAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.cap_rxCPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter / SYS_TotalRunTime);
							
						}else if (StatusArray[i].xHandle == (referee_handler.rxThreadHandle)){		
							
					  	check_SYSData->SYS_RAM.referee_rxRAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.referee_rxCPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter / SYS_TotalRunTime);
							
						}else if (StatusArray[i].xHandle == imu_handler.ThreadHandle){		
							
					  	check_SYSData->SYS_RAM.imu_RAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.imu_CPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter / SYS_TotalRunTime);
							
						}else if (StatusArray[i].xHandle == xTaskGetHandle("IDLE")){		
           		uint32_t delta_idle_time = StatusArray[i].ulRunTimeCounter - lastIdleTime;
							check_SYSData->SYS_CPU.SYS_CPU_usage = 100.0f * (1.0f - ((float)delta_idle_time / Time_differ));
							lastIdleTime =  StatusArray[i].ulRunTimeCounter ;		
					}else if(StatusArray[i].xHandle == xTaskGetHandle("Task_Send") ){
					
							check_SYSData->SYS_RAM.send_RAM = StatusArray[i].usStackHighWaterMark;
							check_SYSData->SYS_CPU.send_CPU = 100.0f *((float)StatusArray[i].ulRunTimeCounter / SYS_TotalRunTime);
					}
			}
		}
		// 1.还剩多少内存可以使用
    check_SYSData->SYS_RAM.SYS_useingRAM = xPortGetFreeHeapSize();
    // 2.最小内存是多少
    check_SYSData->SYS_RAM.SYS_minRAM    = xPortGetMinimumEverFreeHeapSize();
   lsatTotalTime= SYS_TotalRunTime;
	 vPortFree(StatusArray);    //释放内存				
}

/*用于统计运行时间*/
 void configureTimerForRunTimeStats(void)
{
	TimerCounts_50us = 0;
}
 unsigned long getRunTimeCounterValue(void)
{
		
		return (TimerCounts_50us);
};
/* 高精度定时器中断服务函数（定时周期50us） */
void check_TIM_IRQHandle(void)
{
		TimerCounts_50us++;;
	
	__HAL_TIM_CLEAR_FLAG(&htim11,TIM_IT_UPDATE);	
}
