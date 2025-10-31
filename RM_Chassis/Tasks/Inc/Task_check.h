#ifndef _TASK_CHECK_H
#define _TASK_CHECK_H
#include "1_Handler/bsp_referee_handler.h"
#include "1_Handler/bsp_cap_handler.h"
#include "1_Handler/bsp_remote_handler.h"
#include "1_Handler/bsp_can_handler.h"
#include "1_Handler/bsp_error_handler.h"
#include "chassis_handler.h"



typedef struct  {
	//RAM管理
   struct{
	  size_t SYS_useingRAM;
    size_t SYS_minRAM;	
	  uint16_t remote_rxRAM;
		uint16_t can_txRAM;
	  uint16_t can_rxRAM;
		uint16_t referee_rxRAM;
	  uint16_t cap_rxRAM;
		uint16_t cap_txRAM;
		uint16_t chassis_RAM;	
		uint16_t imu_RAM;
		uint16_t send_RAM;
	}SYS_RAM;
 
	
	//任务管理
	UBaseType_t ThreadNum;
	float SYS_TotalRunTime;
	//CPU
	 struct{
		float SYS_CPU_usage;
		float remote_rxCPU;
		float can_txCPU;
	  float can_rxCPU;
		float referee_rxCPU;
	  float cap_rxCPU;
		float cap_txCPU;		
    float chassis_CPU;
	  float imu_CPU;
    float send_CPU;			 		 
	}SYS_CPU;
  uint32_t errorFlag ;
	osEventFlagsId_t  checkEventFlagId;
	
}check_SYSData_t;


extern void check_TIM_IRQHandle(void);
extern check_SYSData_t check_SYSData;

#endif
