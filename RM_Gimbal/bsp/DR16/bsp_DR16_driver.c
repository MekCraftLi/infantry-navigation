/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_DR16_driver.c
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

/************************************头文件*******************************************/

#include "bsp_DR16_driver.h"

/************************************宏定义*******************************************/

/***********************************数据声明******************************************/

/***********************************函数声明******************************************/

/***********************************全局变量******************************************/

/***********************************函数定义******************************************/

/*******************************用户数据定义************************************/
static void sbus_to_rc(DR16_t* DR16, volatile uint8_t* sbus_buf);
static void Remoter_deadband_limit(DR16_t* DR16);
int8_t bsp_DR16_driver_read(DR16_rx_array_t DR16RxBuffer, DR16_t* DR16);

/***********************************接口赋值************************************/

/*******************************************************************************/

int8_t bsp_DR16_driver_init(void* p_container,

                            int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void)) {
    bsp_DR16_driver_t* p_DR16Driver = p_container;
    // usart drive

    if (pf_usart_init == NULL || pf_usart_deinit == NULL) {

        return 0;
    }

    p_DR16Driver->usartInterface.pf_init   = pf_usart_init;
    p_DR16Driver->usartInterface.pf_deinit = pf_usart_deinit;

    // DR16 drive function
    p_DR16Driver->pf_init = bsp_DR16_driver_init;

    p_DR16Driver->pf_read = bsp_DR16_driver_read;

    // init
    p_DR16Driver->usartInterface.pf_init();
    return 0;
}

int8_t bsp_DR16_driver_read(DR16_rx_array_t DR16RxBuffer, DR16_t* DR16) {
    // 将缓冲区的数据复制到数组中去
    sbus_to_rc(DR16, DR16RxBuffer);

    // 设置死区
    Remoter_deadband_limit(DR16);
    return 0;
}

/**
 * @brief          遥控器协议解析
 * @param[in]      sbus_buf: 原生数据指针
 * @param[out]     rc_ctrl: 遥控器数据指
 * @retval         none
 */
static void sbus_to_rc(DR16_t* DR16, volatile uint8_t* sbus_buf) {
    if (sbus_buf == NULL) {
        return;
    }

    DR16->rc.ch0            = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07FF;
    DR16->rc.ch1             = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07FF;
    DR16->rc.ch2             = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07FF;
    DR16->rc.ch3            = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07FF;
    DR16->rc.PoleLeft       = ((sbus_buf[5] >> 4) & 0x000C) >> 2;
    DR16->rc.PoleRight      = ((sbus_buf[5] >> 4) & 0x0003);
    DR16->mouse.x           = (sbus_buf[6]) | (sbus_buf[7] << 8);
    DR16->mouse.y           = (sbus_buf[8]) | (sbus_buf[9] << 8);
    DR16->mouse.z           = (sbus_buf[10]) | (sbus_buf[11] << 8);
    DR16->mouse.keyLeft     = sbus_buf[12];
    DR16->mouse.keyRight    = sbus_buf[13];
    DR16->keyBoard.key_code = sbus_buf[14] | (sbus_buf[15] << 8);

    // your control code
    DR16->rc.ch4 = (sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF;

    DR16->rc.RightX     = DR16->rc.ch0  - RC_CH_VALUE_OFFSET;
    DR16->rc.RightY     = DR16->rc.ch1 - RC_CH_VALUE_OFFSET;
    DR16->rc.LeftX      = DR16->rc.ch2 - RC_CH_VALUE_OFFSET;
    DR16->rc.LeftY      = DR16->rc.ch3 - RC_CH_VALUE_OFFSET;
    DR16->rc.Dial_Wheel = DR16->rc.ch4 - RC_CH_VALUE_OFFSET;
}

// 设置死区限制
static void rc_deadband_limit(int16_t* input, int16_t dealine) {
    if (*input < dealine && *input > -dealine) {
        *input = 0;
    }
}

static void Remoter_deadband_limit(DR16_t* DR16) {
    rc_deadband_limit(&DR16->rc.RightX, RC_DEADLINE);
    rc_deadband_limit(&DR16->rc.RightY, RC_DEADLINE);
    rc_deadband_limit(&DR16->rc.LeftX, RC_DEADLINE);
    rc_deadband_limit(&DR16->rc.LeftY, RC_DEADLINE);
    rc_deadband_limit(&DR16->rc.Dial_Wheel, RC_DEADLINE);
}
