/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_ImgTmnLink_driver.c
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



/************************************头文件*******************************************/
#include "bsp_ImgTmnLink_driver.h"
#include <stdio.h>
#include <string.h>
/************************************宏定义*******************************************/
#define RC_DEADLINE        50
/***********************************数据声明******************************************/

/***********************************函数声明******************************************/
int8_t bsp_ImgTmnLink_driver_read(ImgLink_rx_array_t ImgLinkRxBuffer, ImgLinkCommand_t* ImgLinkData);
static void Remoter_deadband_limit( ImgLinkCommand_t* ImgLinkData);
/***********************************全局变量******************************************/

/***********************************函数定义******************************************/

int8_t bsp_ImgTmnLink_driver_init(void* p_container, int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void)) {
    bsp_ImgTmnLink_driver_t* p_ImgTmnLinkDriver = p_container;
    // usart drive

    if (pf_usart_init == NULL || pf_usart_deinit == NULL) {

        return 0;
    }

    p_ImgTmnLinkDriver->usartInterface.pf_init   = pf_usart_init;
    p_ImgTmnLinkDriver->usartInterface.pf_deinit = pf_usart_deinit;

    p_ImgTmnLinkDriver->pf_init = bsp_ImgTmnLink_driver_init;

    p_ImgTmnLinkDriver->pf_read = bsp_ImgTmnLink_driver_read;

    p_ImgTmnLinkDriver->usartInterface.pf_init();

    return 0;
}

int8_t bsp_ImgTmnLink_driver_read(ImgLink_rx_array_t ImgLinkRxBuffer, ImgLinkCommand_t* ImgLinkData) {
	
    // 将缓冲区的数据复制到结构体中去
    ImgLinkBufTypeDef imgBuf;
    memcpy(&imgBuf, ImgLinkRxBuffer, ImgLink_RxMessLen);
	if(imgBuf.frame == 0X53A9){
    ImgLinkData->ctrlStickHrznR = imgBuf.ch0 - 1024;
    ImgLinkData->ctrlStickVrtR  = imgBuf.ch1 - 1024;
    ImgLinkData->ctrlStickHrznL = imgBuf.ch3 - 1024;
    ImgLinkData->ctrlStickVrtL  = imgBuf.ch2 - 1024;
    ImgLinkData->gear           = imgBuf.gear;
    ImgLinkData->pause          = imgBuf.pause;
    ImgLinkData->func           = imgBuf.func;
    ImgLinkData->rev            = imgBuf.rev;
    ImgLinkData->dial           = imgBuf.dail - 1024;
    ImgLinkData->trigger        = imgBuf.trigger;
    ImgLinkData->axisX          = imgBuf.mouseX;
    ImgLinkData->axisY          = imgBuf.mouseY;
    ImgLinkData->axisZ          = imgBuf.scroll;
    ImgLinkData->btnL           = imgBuf.leftBtn >> 1;
    ImgLinkData->btnR           = imgBuf.rightBtn>> 1;
    ImgLinkData->btnM           = imgBuf.midBtn>> 1;
    ImgLinkData->key.keyByte    = imgBuf.key.keyByte;
		Remoter_deadband_limit(ImgLinkData);
	}
    return 0;
}
// 设置死区限制
static void rc_deadband_limit(int16_t* input, int16_t dealine) {
    if (*input < dealine && *input > -dealine) {
        *input = 0;
    }
}
static void Remoter_deadband_limit( ImgLinkCommand_t* ImgLinkData)
	{
    rc_deadband_limit(&ImgLinkData->axisX, RC_DEADLINE);
    rc_deadband_limit(&ImgLinkData->axisY, RC_DEADLINE);
	  rc_deadband_limit(&ImgLinkData->ctrlStickVrtR, RC_DEADLINE);
    rc_deadband_limit(&ImgLinkData->ctrlStickHrznR, RC_DEADLINE);
		rc_deadband_limit(&ImgLinkData->ctrlStickHrznL, RC_DEADLINE);

}
