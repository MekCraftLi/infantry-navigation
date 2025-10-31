/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               chassis_control_handler.h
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
#ifndef __CHASSIS_CONTROL_HANDLER_H
#define __CHASSIS_CONTROL_HANDLER_H





/************************************头文件*******************************************/
#include "chassis_control.h"



/************************************宏定义*******************************************/
// #define



/***********************************接口数据声明**************************************/
typedef struct {
    
    chassis_totalState_t totalState;
		
    struct {
        uint8_t cap_limit_flag; // 容量限制标志
        uint8_t woundedFlag;    // 受伤标志
				int16_t woundedTime;
				uint8_t escapeFlag;     // 逃跑标志位
				uint8_t slopeFlag;		// 斜坡标志位
    } chassisFlag;
	
		PID_t chassis_x_pid;
		
	   float IMURealWZ;
	
} chassis_Data_t;


/***********************************接口函数声明**************************************/

extern void chassis_control_handler_init(chassis_Data_t* controlData);

extern void chassis_control_handler_init(chassis_Data_t* controlData);
extern void chassis_control_update(chassis_Data_t* controlData);
extern void chassis_getRealSpeed(chassis_Data_t* controlData);
extern void chassis_getTargetSpeed(chassis_Data_t* controlData);
extern void chassis_setTargetSpeed(chassis_Data_t* controlData);
extern void chassis_setTargetMotorValue(chassis_Data_t* controlData);
extern void chassis_motorControlPID(chassis_Data_t* controlData);

extern void chassis_getTargetPower(chassis_Data_t* controlData);
/*************************************************************************************/



#endif // __CHASSIS_CONTROL_HANDLER_H
