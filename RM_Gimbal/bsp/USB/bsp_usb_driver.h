/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_usb_driver.h
** @author:             Li JiaHao
** @date:               2024-09-25
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li JiaHao
** @date:               2024-09-25
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/
#ifndef __BSP_USB_DRIVER_H__
#define __BSP_USB_DRIVER_H__
/************************************头文件*******************************************/
#include "main.h"
#include "usb_device.h"
/************************************宏定义*******************************************/

/***********************************接口数据声明**************************************/


typedef struct
{
    int8_t (*pf_intcallback)(uint8_t *pData);
} usb_interuption_interface_t;

typedef struct
{
    usb_interuption_interface_t interuption_interface;

    int8_t (*pf_init)(void *p_container, int8_t (*pf_intcallback)(uint8_t *pData));

    int8_t (*pf_write)(uint8_t *data, uint16_t size);

    int8_t (*pf_readInit)(void);

    int8_t (*pf_IRQHandler)(void *p_container, uint8_t *Data, uint16_t size);
} bsp_usb_driver_t;

/***********************************接口函数声明**************************************/
extern int8_t bsp_usb_driver_init(void *p_container,
                                    int8_t (*pf_intcallback)(uint8_t *pData));

#endif // __BSP_USB_DRIVER_H__
