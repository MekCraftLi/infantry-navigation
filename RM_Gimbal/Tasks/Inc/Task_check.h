#ifndef _TASK_CHECK_H
#define _TASK_CHECK_H

#include "1_Handler/bsp_remote_handler.h"
#include "1_Handler/bsp_can_handler.h"
#include "1_Handler/bsp_error_handler.h"
#include "1_Handler/bsp_CyberGear_handler.h"
#include "1_Handler/bsp_pc_handler.h"
#include "gimbal_handler.h"

typedef struct  {
	//RAM管理
   struct{
	  size_t SYS_useingRAM;
    size_t SYS_minRAM;	
	  uint16_t remote_rxRAM;
		uint16_t can_txRAM;
	  uint16_t can_rxRAM;
		uint16_t pc_rxRAM;
		uint16_t pc_txRAM;
		uint16_t gimable_RAM;	
		uint16_t imu_RAM;
	}SYS_RAM;
 
	//任务管理
	UBaseType_t ThreadNum;
	//CPU
	 struct{
		float SYS_CPU_usage;
		float remote_rxCPU;
		float can_txCPU;
	  float can_rxCPU;	
    float gimbal_CPU;
		float pc_rxCPU;
		float pc_txCPU;
	  float imu_CPU;			 
	}SYS_CPU;
	 
  uint32_t errorFlag;
	
	
}check_SYSData_t;


extern void check_TIM_IRQHandle(void);
extern check_SYSData_t check_SYSData;

#endif
