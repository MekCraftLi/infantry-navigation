/**
 ***********************************************************************************************************************
 * @file           : Bsp-PwrMeter.h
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




/* Define to prevent recursive inclusion -----------------------------------------------------------------------------*/

#ifndef __BSP_PWRMETER_DRIVER_H
#define __BSP_PWRMETER_DRIVER_H




/*-------- includes --------------------------------------------------------------------------------------------------*/

#include <stdint.h>




/*-------- typedef ---------------------------------------------------------------------------------------------------*/

typedef uint8_t PwrMeterArrTypeDef[64];

typedef struct {
    float voltage;
    float current;
    float power;
    float energy;
} PowerDataTypeDef;

typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
} bspPwrMeterUsartDriverTypeDef;

typedef struct {
    bspPwrMeterUsartDriverTypeDef usartInterface;
    int8_t (*pf_init)(void* p_container, int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void));

    int8_t (*pf_read)(PwrMeterArrTypeDef, PowerDataTypeDef*);

} bspPwrMeterDriverTypeDef;




/*-------- define ----------------------------------------------------------------------------------------------------*/





/*-------- macro -----------------------------------------------------------------------------------------------------*/





/*-------- variables -------------------------------------------------------------------------------------------------*/





/*-------- function prototypes ---------------------------------------------------------------------------------------*/

int8_t bspPwrMeterDriverInit(void* p_container, int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void));




#endif /* __BSP_PWRMETER_DRIVER_H */
