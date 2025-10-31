/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_ImgTmnLink_driver.h
** @author:             Li JiaHao
** @date:               2024-10-05
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li JiaHao
** @date:               2024-10-05
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/
#ifndef __BSP_IMGTMNLINK_DRIVER_H__
#define __BSP_IMGTMNLINK_DRIVER_H__
/************************************头文件*******************************************/
#include "main.h"
#include <stdbool.h>
/************************************宏定义*******************************************/

// 图传链路解包数据长度 42 Byte
#define ImgLink_RX_BUF_NUM 42u

// 图传链路接收数据长度 12 Byte
#define ImgLink_RxMessLen  21u
/***********************************接口数据声明**************************************/

typedef uint8_t ImgLink_rx_array_t[ImgLink_RX_BUF_NUM];

typedef __packed struct {
    uint16_t frame;

   __packed uint32_t ch0      : 11; // 1 Byte 3 Bit
   __packed uint32_t ch1      : 11; // 3 Byte 6 Bit
   __packed uint32_t ch2      : 11; // 4 Byte 1 Bit
   __packed uint32_t ch3      : 11; // 5 Byte 4 Bit
   __packed uint32_t gear     : 2;  // 5 Byte 6 Bit
   __packed uint32_t pause    : 1;  // 5 Byte 7 Bit
   __packed uint32_t func     : 1;  // 6 Byte
   __packed uint32_t rev      : 1;  // 6 Byte 1 Bit
   __packed uint32_t dail     : 11; // 7 Byte 4 Bit
   __packed uint32_t trigger  : 1;  // 7 Byte 5 Bit
   __packed uint32_t mouseX   : 16;
   __packed uint32_t mouseY   : 16;
   __packed uint32_t scroll   : 16;
	 __packed uint32_t fill  : 2;  //适配实际情况
   __packed uint32_t leftBtn  : 2;
   __packed uint32_t rightBtn : 2;
   __packed uint32_t midBtn   : 2;
	
    __packed union {
        __packed struct {
            uint32_t keyW     : 1;
            uint32_t keyS     : 1;
            uint32_t keyA     : 1;
            uint32_t keyD     : 1;
            uint32_t keyShift : 1;
            uint32_t Ctrl     : 1;
            uint32_t keyQ     : 1;
            uint32_t keyE     : 1;
            uint32_t keyR     : 1;
            uint32_t keyF     : 1;
            uint32_t keyG     : 1;
            uint32_t keyZ     : 1;
            uint32_t keyX     : 1;
            uint32_t keyC     : 1;
            uint32_t keyV     : 1;
            uint32_t keyB     : 1;
        } keyBit;
     __packed  uint16_t keyByte;
    } key;

} ImgLinkBufTypeDef;

typedef struct {
	int16_t ctrlStickHrznR;
	int16_t ctrlStickVrtR;
	int16_t ctrlStickHrznL;
	int16_t ctrlStickVrtL;
	
	uint8_t pause;
	uint8_t func;
	uint8_t rev;
	int8_t dial;
	uint8_t trigger;
	uint8_t gear;
	int16_t axisX;
	int16_t axisY;
	int16_t axisZ;
	uint8_t btnL;
	uint8_t btnR;
	uint8_t btnM;
	
	__packed union {
        __packed struct {
            uint32_t keyW     : 1;
            uint32_t keyS     : 1;
            uint32_t keyA     : 1;
            uint32_t keyD     : 1;
            uint32_t keyShift : 1;
            uint32_t Ctrl     : 1;
            uint32_t keyQ     : 1;
            uint32_t keyE     : 1;
            uint32_t keyR     : 1;
            uint32_t keyF     : 1;
            uint32_t keyG     : 1;
            uint32_t keyZ     : 1;
            uint32_t keyX     : 1;
            uint32_t keyC     : 1;
            uint32_t keyV     : 1;
            uint32_t keyB     : 1;
        } keyBit;
        uint16_t keyByte;
    } key;
	
} ImgLinkCommand_t;

typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
} bsp_ImgLink_driver_usart_interface_t;


typedef struct {
    bsp_ImgLink_driver_usart_interface_t usartInterface;
    int8_t (*pf_init)(void* p_container, int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void));

    int8_t (*pf_read)(ImgLink_rx_array_t rawData, ImgLinkCommand_t* ImgLinkData);

} bsp_ImgTmnLink_driver_t;
/***********************************接口函数声明**************************************/
extern int8_t bsp_ImgTmnLink_driver_init(void* p_container, int8_t (*pf_usart_init)(void),
                                         int8_t (*pf_usart_deinit)(void));
#endif //__BSP_IMGTMNLINK_DRIVER_H__
