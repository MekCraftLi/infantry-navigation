/**
 ***********************************************************************************************************************
 * @file           : Bsp-PwrMeter-Driver.c
 * @brief          : 功率计驱动
 * @author         : 李嘉豪
 * @date           : 2025-04-04
 ***********************************************************************************************************************
 * @attention
 *
 * None
 *
 ***********************************************************************************************************************
 **/




/* ------- includes --------------------------------------------------------------------------------------------------*/

#include "Bsp-PwrMeter-Driver.h"
#include <stdio.h>




/* ------- typedef ---------------------------------------------------------------------------------------------------*/





/* ------- define ----------------------------------------------------------------------------------------------------*/





/* ------- macro -----------------------------------------------------------------------------------------------------*/





/* ------- variables -------------------------------------------------------------------------------------------------*/





/* ------- function prototypes ---------------------------------------------------------------------------------------*/

static int8_t bspPwrMeterDriverRead(PwrMeterArrTypeDef, PowerDataTypeDef*);




/* ------- function implement ----------------------------------------------------------------------------------------*/


int8_t bspPwrMeterDriverInit(void* p_container, int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void)) {
    bspPwrMeterDriverTypeDef* pPwrMeterDriver = p_container;
    // usart drive

    if (pf_usart_init == NULL || pf_usart_deinit == NULL) {

        return 0;
    }
    pPwrMeterDriver->usartInterface.pf_init   = pf_usart_init;
    pPwrMeterDriver->usartInterface.pf_deinit = pf_usart_deinit;

    // DR16 drive function
    pPwrMeterDriver->pf_init = bspPwrMeterDriverInit;

    pPwrMeterDriver->pf_read = bspPwrMeterDriverRead;


    // init
    pPwrMeterDriver->usartInterface.pf_init();
    return 0;
}

int8_t bspPwrMeterDriverRead(PwrMeterArrTypeDef buff, PowerDataTypeDef* pPowerData) {
    sscanf((const char*)buff, "Voltage:%f,Current:%f,Power:%f,Energy%f", &pPowerData->voltage, &pPowerData->current,
           &pPowerData->power, &pPowerData->energy);
		return 0;
}

