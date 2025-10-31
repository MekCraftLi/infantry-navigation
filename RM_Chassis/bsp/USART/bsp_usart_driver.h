/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_usart_driver.h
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
#ifndef __BSP_USART_DRIVER_H
#define __BSP_USART_DRIVER_H





/************************************头文件*******************************************/
#include "usart.h"
#include <string.h>




/************************************宏定义*******************************************/
//#define 



/***********************************接口数据声明**************************************/
typedef struct{
    int8_t (*pf_intcallback)(uint8_t *pData);
}usart_interuption_interface_t;

typedef struct{
    usart_interuption_interface_t interuption_interface;
	
	 int8_t (*pf_init                  )(void *p_container,int8_t (*pf_intcallback)(uint8_t *pData));
	
   int8_t (*pf_write                 )(UART_HandleTypeDef *,uint8_t *, uint16_t );
	int8_t (*pf_write_DMA                 )(UART_HandleTypeDef *,uint8_t *, uint16_t );
	int8_t (*pf_readInit              )(UART_HandleTypeDef *,uint8_t *, uint16_t );
   int8_t (*pf_IRQHandler            )(void *p_container, 
                                        UART_HandleTypeDef *huart,
                                        uint8_t *pData,
                                          uint16_t bufLen);
    int8_t (*pf_readDoubleInit       )(  UART_HandleTypeDef *huart,
                                                uint8_t *pData1,
                                                uint8_t *pData2, 
                                                uint16_t bufLen);
    int8_t (*pf_doubleIRQHandler     )(void *p_container,
                                                    UART_HandleTypeDef *huart,
                                                    uint8_t *pData1,
                                                    uint8_t *pData2,
                                                    uint16_t bufLen);   
    int8_t (*pf_readFullDoubleInit   )(  UART_HandleTypeDef *huart,
                                                    uint8_t *pData1,
                                                    uint8_t *pData2 ,
                                                    uint16_t bufLen);
     int8_t (*pf_fulldoubleIRQHandler)(void *p_container, 
                                                   UART_HandleTypeDef *huart,
                                                        uint8_t *pData1,
                                                        uint8_t *pData2,
                                                        uint16_t bufLen,
                                                        uint16_t Size);
}bsp_usart_driver_t;



/***********************************接口函数声明**************************************/
extern int8_t bsp_usart_driver_init(void *p_container,
																		int8_t (*pf_intcallback)(uint8_t *pData));


/*************************************************************************************/



#endif	 // __BSP_USART_DRIVER_H 

