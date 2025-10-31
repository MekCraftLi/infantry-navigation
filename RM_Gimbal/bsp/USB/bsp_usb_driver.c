/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_usb_driver.c
** @author:             Li JiaHao
** @date:               2024-09-25
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li Jiahao
** @date:               2024-09-25
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/

/************************************头文件*******************************************/

#include "bsp_usb_driver.h"
#include "usbd_cdc_if.h"

/************************************宏定义*******************************************/

/***********************************数据声明******************************************/

/***********************************函数声明******************************************/
int8_t bsp_usb_driver_Transmit(uint8_t* data, uint16_t size);

int8_t bsp_usb_driver_readInit(void);
int8_t bsp_usb_driver_read(void* container, uint8_t* Data, uint16_t size);
/***********************************全局变量******************************************/

/***********************************函数定义******************************************/
int8_t bsp_usb_driver_init(void* p_container,
                           int8_t ( * pf_intcallback)(uint8_t* pData))
{
    bsp_usb_driver_t* p_usbDriver = p_container;
    // interuption

    if (pf_intcallback == NULL)
    {
        return 0;
    }

    p_usbDriver->interuption_interface.pf_intcallback = pf_intcallback;

    // bsp_usart_drive
    p_usbDriver->pf_init = bsp_usb_driver_init;
    p_usbDriver->pf_write = bsp_usb_driver_Transmit;
    p_usbDriver->pf_readInit = bsp_usb_driver_readInit;
    p_usbDriver->pf_IRQHandler = bsp_usb_driver_read;


    return 0;
}

int8_t bsp_usb_driver_Transmit(uint8_t* data, uint16_t size)
{
    CDC_Transmit_FS(data, size);

    return 0;
}

int8_t bsp_usb_driver_readInit(void)
{
    
    return 0;
}

int8_t bsp_usb_driver_read(void* container, uint8_t* Data, uint16_t size)
{
    bsp_usb_driver_t* p_usbDriver = container;
    p_usbDriver->interuption_interface.pf_intcallback(Data);
    return 0;
}
