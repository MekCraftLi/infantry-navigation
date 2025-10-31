/**
 ***********************************************************************************************************************
 * @file           : Bsp-Rng-Hanlder.c
 * @brief          : RNG数据处理线程
 * @author         : 李嘉豪
 * @date           : 2025-03-31
 ***********************************************************************************************************************
 * @attention
 *
 * None
 *
 ***********************************************************************************************************************
 **/




/* ------- includes --------------------------------------------------------------------------------------------------*/

#include "Bsp-Rng-Handler.h"




/* ------- typedef ---------------------------------------------------------------------------------------------------*/





/* ------- define ----------------------------------------------------------------------------------------------------*/





/* ------- macro -----------------------------------------------------------------------------------------------------*/





/* ------- variables -------------------------------------------------------------------------------------------------*/

BspRNGHandlerTypeDef bspRNGHandler;
static BspRNGDriverTypeDef rngDriver;




/* ------- function prototypes ---------------------------------------------------------------------------------------*/





/* ------- function implement ----------------------------------------------------------------------------------------*/

int8_t bspRNGHandlerInit(void) {
    if (false != bspRNGHandler.initFlag) {
        return 0;
    }


    /* 5, Init                            */
    bspRNGDriverInit(&rngDriver);

    bspRNGHandler.initFlag = true;
    return 0;
}

int8_t bspRNGHandlerCallback(uint32_t data) {
    if (false == bspRNGHandler.initFlag) {
        return -1;
    }

    bspRNGHandler.rngData = data;



    return 0;
}

void HAL_RNG_ReadyDataCallback(RNG_HandleTypeDef* hrng, uint32_t data) { bspRNGHandlerCallback(data); }


int8_t bspRNGHandlerGetRangeRandom(uint32_t min, uint32_t max, uint32_t* result) {
    if (false == bspRNGHandler.initFlag) {
        return -1;
    }

    if (min >= max) {
        return -2;
    }

    *result = bspRNGHandler.rngData % (max - min) + min;
    HAL_RNG_GenerateRandomNumber_IT(&hrng);

    return 0;
}
