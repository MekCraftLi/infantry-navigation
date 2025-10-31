/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_cap_driver.c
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
#include "bsp_cap_driver.h"
#include "init.h"



/************************************宏定义*******************************************/




/***********************************数据声明******************************************/



/***********************************函数声明******************************************/



/***********************************全局变量******************************************/



/***********************************函数定义******************************************/





/*******************************用户数据定义************************************/

/***********************************接口赋值************************************/
int8_t bsp_cap_driver_write(void* p_container, Cap_tx_data_t* capTxData, float realPower, uint16_t maxPower,
                            uint16_t realBuffer, uint16_t maxBuffer, uint8_t enFlag, uint8_t killFlag,
                            uint8_t superFlag);
int8_t bsp_cap_driver_read(void* p_container, cap_rx_array_t capRxBuffer, float* p_capPower, float *chassis_power,float* p_voltage,
                           uint8_t* p_errorFlag, uint8_t* p_lowVFlag, uint8_t* p_highVFlag);


/*******************************************************************************/

int8_t bsp_cap_driver_init(void* p_container,

                           int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),
                           int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size),

                           void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                           void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                           uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size)) {
    bsp_cap_driver_t* p_capDriver = p_container;
    // usart drive
    if (pf_usart_init == NULL || pf_usart_deinit == NULL || pf_usart_write == NULL) {

        return 0;
    }
    p_capDriver->p_usartDriverInterface.pf_init   = pf_usart_init;
    p_capDriver->p_usartDriverInterface.pf_deinit = pf_usart_deinit;
    p_capDriver->p_usartDriverInterface.pf_write  = pf_usart_write;
    // crc function

    if (pf_append_crc8 == NULL || pf_append_crc16 == NULL || pf_verify_crc16 == NULL) {

        return 0;
    }
    p_capDriver->p_crcInterface.pf_append_crc8  = pf_append_crc8;
    p_capDriver->p_crcInterface.pf_append_crc16 = pf_append_crc16;
    p_capDriver->p_crcInterface.pf_verify_crc16 = pf_verify_crc16;

    // cap drive function
    p_capDriver->pf_init  = bsp_cap_driver_init;
    p_capDriver->pf_write = bsp_cap_driver_write;
    p_capDriver->pf_read  = bsp_cap_driver_read;


    // init
    p_capDriver->p_usartDriverInterface.pf_init();
    return 0;
}

int8_t bsp_cap_driver_write(void* p_container, Cap_tx_data_t* capTxData, float realPower, uint16_t maxPower,
                            uint16_t realBuffer, uint16_t maxBuffer, uint8_t enFlag, uint8_t killFlag,
                            uint8_t superFlag) {
    bsp_cap_driver_t* p_capDriver = p_container;

    cap_tx_array_t capTxBuffer = {0};

    capTxData->frame_header.sof      = 0x55;
    capTxData->tx_data.chassis_power = realPower;
    capTxData->tx_data.buffer_power  = realBuffer;
    capTxData->tx_data.limit_power   = maxPower;

    capTxData->tx_data.limit_buffer_power = maxBuffer;

    capTxData->tx_data.cap_en      = enFlag;
    capTxData->tx_data.kill_myself = killFlag;
    capTxData->tx_data.superFlag   = superFlag;

    // 在帧头和帧尾加入CRC校验
    p_capDriver->p_crcInterface.pf_append_crc8(&capTxData->frame_header.sof, LEN_FRAME_HEADER);
    p_capDriver->p_crcInterface.pf_append_crc16(&capTxData->frame_header.sof, CAP_TX_PACKET);

    memcpy(&capTxBuffer, capTxData, CAP_TX_PACKET);
    capTxBuffer[CAP_TX_PACKET] = '\n';
    p_capDriver->p_usartDriverInterface.pf_write(capTxBuffer, CAP_TX_BUFFER);
    return 0;
}

int8_t bsp_cap_driver_read(void* p_container, cap_rx_array_t capRxBuffer, float* p_capPower, float *chassis_power,float* p_voltage,
                           uint8_t* p_errorFlag, uint8_t* p_lowVFlag, uint8_t* p_highVFlag) {
    bsp_cap_driver_t* p_capDriver = p_container;
    Cap_rx_data_t capRxData       = {0};
#if 0
            cap_rx_array_t capBuffer = {0};
            memcpy(&capBuffer, capRxBuffer, CAP_RX_PACKET);
#endif
    if (capRxBuffer[SOF_ADDR] == FRAME_HEADER) {
        if (p_capDriver->p_crcInterface.pf_verify_crc16(capRxBuffer, CAP_RX_PACKET) == 1) {
            memcpy(&capRxData, capRxBuffer, CAP_RX_PACKET);

            *p_capPower   = (float)capRxData.rx_data.cap_power / 100.0f - 250.0f;
            *chassis_power = (float)capRxData.rx_data.chassis_power / 100.0f;
            *p_voltage    = (float)capRxData.rx_data.cap_vot / 100.0f;
            *p_errorFlag  = capRxData.rx_data.error_flag;
            *p_lowVFlag   = capRxData.rx_data.cap_low_flag;
            *p_highVFlag  = capRxData.rx_data.cap_over_normal;
        }
    }
    return 0;
}
