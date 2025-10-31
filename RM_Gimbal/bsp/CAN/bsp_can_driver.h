/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_can_driver.h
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
#ifndef __BSP_CAN_DRIVER_H
#define __BSP_CAN_DRIVER_H





/************************************头文件*******************************************/
#include "can.h"



/************************************宏定义*******************************************/
//#define 



/***********************************接口数据声明**************************************/
typedef struct
{
    CAN_HandleTypeDef *Canx;
    CAN_RxHeaderTypeDef CAN_RxHeader;
    uint8_t RxBuffer[8];
} Can_rx_Data_t;

typedef struct{
    int8_t (*pf_intcallback)(Can_rx_Data_t *pData);
}bsp_can_driver_interuption_interface_t;



typedef struct{
    bsp_can_driver_interuption_interface_t interuption_interface;
	 	 int8_t (*pf_init )(void *p_container,int8_t (*pf_intcallback)(Can_rx_Data_t *pData));
	   void (*pf_readInit)(CAN_HandleTypeDef *hcanx);
	   void (*pf_read)(void *p_container, CAN_HandleTypeDef *hcanx);
	   void (*pf_write)(CAN_HandleTypeDef *hcanx,uint32_t id_type, uint32_t id, uint8_t *data,uint32_t size);
			
}bsp_can_driver_t;


/***********************************接口函数声明**************************************/
extern int8_t bsp_can_driver_init(void *p_container,
	                           int8_t (*pf_intcallback)(Can_rx_Data_t *pData));


/*************************************************************************************/



#endif	 // __BSP_CAN_DRIVER_H 



#ifndef __BSP_CAN_DRIVER_H
#define __BSP_CAN_DRIVER_H




//为CAN通讯提供初始化接口
#endif
