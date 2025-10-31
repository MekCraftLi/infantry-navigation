/******************************** Copyright (h)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_DR16_driver.h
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
#ifndef __BSP_DR16_DRIVER_H
#define __BSP_DR16_DRIVER_H

/************************************头文件*******************************************/

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>


/************************************宏定义*******************************************/

#define RC_CH_VALUE_MIN    ((uint16_t)364)
#define RC_CH_VALUE_OFFSET ((uint16_t)1024)
#define RC_CH_VALUE_MAX    ((uint16_t)1684)
// 遥控器死区
#define RC_DEADLINE        1

#define Remote_RXMessLen   18u
// 缓存区
#define DR16_RX_BUF_NUM    36u



/***********************************接口数据声明**************************************/

typedef uint8_t DR16_rx_array_t[DR16_RX_BUF_NUM];

typedef struct {
    struct {
			  uint16_t ch0;
        uint16_t ch1;
        uint16_t ch2;
        uint16_t ch3;
			  uint16_t ch4;
        int16_t RightX;
        int16_t RightY;
        int16_t LeftX;
        int16_t LeftY;
        uint8_t PoleLeft;
        uint8_t PoleRight;
        int16_t Dial_Wheel; // 拨轮
    } rc;                   // 遥控器接收到的原始值。
    // 12 Byte

    struct {
        int16_t x;
        int16_t y;
        int16_t z;

        uint8_t keyLeft;
        uint8_t keyRight;

    } mouse;
    // 8 Byte

    union { // union联合体用法
        uint16_t key_code;
        struct { // 位域的使用
            bool press_W     : 1;
            bool press_S     : 1;
            bool press_A     : 1;
            bool press_D     : 1;

            bool press_Shift : 1;
            bool press_Ctrl  : 1;
            bool press_Q     : 1;
            bool press_E     : 1;

            bool press_R     : 1;
            bool press_F     : 1;
            bool press_G     : 1;
            bool press_Z     : 1;

            bool press_X     : 1;
            bool press_C     : 1;
            bool press_V     : 1;
            bool press_B     : 1;
        } Key_Code;
    } keyBoard;

    // 2 Byte

} DR16_t;



// Define the related functions about common USART driver
typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
} bsp_DR16_driver_usart_interface_t;

typedef struct {
    bsp_DR16_driver_usart_interface_t usartInterface;

    // 初始化
    int8_t (*pf_init)(void* p_container, int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void));

    // 解包
    int8_t (*pf_read)(DR16_rx_array_t DR16RxBuffer, DR16_t* DR16);

} bsp_DR16_driver_t;
/***********************************接口函数声明**************************************/

extern int8_t bsp_DR16_driver_init(void* p_container, int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void));

/*************************************************************************************/

#endif // __BSP_DR16_DRIVER_H
