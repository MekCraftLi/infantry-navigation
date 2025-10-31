/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_pc_driver.c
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
#include "bsp_pc_driver.h"
#include "bsp_dwt.h"




/************************************宏定义*******************************************/




/***********************************数据声明******************************************/



/***********************************函数声明******************************************/



/***********************************全局变量******************************************/



/***********************************函数定义******************************************/





/*******************************用户数据定义************************************/

/***********************************接口赋值************************************/
int8_t bsp_pc_driver_write(void* p_container,
                           pc_tx_data_t* txData,
                           float realYawAngle,
                           float realPitchAngle,
                           PCState_e PC_state,
                           uint8_t enFlag,
                           uint8_t enemyColor,
													 uint8_t  rotate_delay,
						   uint8_t stopLog,
							 float speed, float direction);
int8_t bsp_pc_driver_read(void* p_container,
                          pc_rx_array_t pcRxBuffer,
                          pc_rx_data_t* rxData);

/*******************************************************************************/

int8_t bsp_pc_driver_init(void* p_container,
#if USB_MODE
    int8_t ( * pf_usb_init)(void),
    int8_t ( * pf_usb_deinit)(void),
    int8_t ( * pf_usb_write)(uint8_t* pdata, uint16_t size),
#else

    int8_t ( * pf_usart_init)(void),
    int8_t ( * pf_usart_deinit)(void),
    int8_t ( * pf_usart_write)(uint8_t* pdata, uint16_t size),
#endif

        void ( * pf_append_crc8)(uint8_t* pdata, uint16_t size),
        void ( * pf_append_crc16)(uint8_t* pdata, uint32_t size),
        uint8_t ( * pf_verify_crc16)(uint8_t* pdata, uint32_t size))
{
    bsp_pc_driver_t* p_pcDriver = p_container;


#if USB_MODE

    //usb drive
    if (pf_usb_init == NULL ||
            pf_usb_deinit == NULL ||
            pf_usb_write == NULL)
    {
        return 0;
    }

    p_pcDriver->p_usbDriverInterface.pf_init = pf_usb_init;
    p_pcDriver->p_usbDriverInterface.pf_deinit = pf_usb_deinit;
    p_pcDriver->p_usbDriverInterface.pf_write = pf_usb_write;
#else

    //usart drive
    if (pf_usart_init   == NULL ||
            pf_usart_deinit == NULL  ||
            pf_usart_write ==  NULL)
    {

        return 0;

    }

    p_pcDriver->p_usartDriverInterface.pf_init = pf_usart_init;
    p_pcDriver->p_usartDriverInterface.pf_deinit = pf_usart_deinit;
    p_pcDriver->p_usartDriverInterface.pf_write = pf_usart_write;
#endif //USB_MODE

    //crc function

    if (pf_append_crc8   == NULL ||
            pf_append_crc16  == NULL ||
            pf_verify_crc16  == NULL)
    {

        return 0;

    }

    p_pcDriver->p_crcInterface.pf_append_crc8 = pf_append_crc8;
    p_pcDriver->p_crcInterface.pf_append_crc16 = pf_append_crc16;
    p_pcDriver->p_crcInterface.pf_verify_crc16 = pf_verify_crc16;

    //pc drive function
    p_pcDriver->pf_init  =  bsp_pc_driver_init;
    p_pcDriver->pf_write =  bsp_pc_driver_write;
    p_pcDriver->pf_read  =  bsp_pc_driver_read;


    // init
#if USB_MODE
    p_pcDriver->p_usbDriverInterface.pf_init();
#else
    p_pcDriver->p_usartDriverInterface.pf_init();
#endif

    return 0 ;
}

int8_t bsp_pc_driver_write(void* p_container,
                           pc_tx_data_t* txData,
                           float realYawAngle,
                           float realPitchAngle,
                           PCState_e PC_state,
                           uint8_t enFlag,
                           uint8_t enemyColor,
													 uint8_t  singleBulletDelay,
						   uint8_t stopLog,
							 float speed, float direction)
{
    bsp_pc_driver_t* p_pcDriver = p_container;
    pc_tx_array_t pcTxBuffer = {0};

    txData->frame_header.sof = 0xA5;
    txData->tx_data.realYawAngle = -realYawAngle;
    txData->tx_data.realPitchAngle = realPitchAngle;
    txData->tx_data.PC_state = PC_state;
    txData->tx_data.enFlag = enFlag;
    txData->tx_data.enemyColor = enemyColor;
		txData->tx_data.stopLog = stopLog;
		txData->tx_data.singleBulletDelay = singleBulletDelay;
		txData->tx_data.speed = speed;
		txData->tx_data.direction = -direction;
    //在帧头和帧尾加入CRC校验
    p_pcDriver->p_crcInterface.pf_append_crc8( &txData->frame_header.sof,
                              LEN_FRAME_HEADER);
    p_pcDriver->p_crcInterface.pf_append_crc16( &txData->frame_header.sof,
                              sizeof(pc_tx_data_t));
		
    memcpy( &pcTxBuffer, txData, sizeof(pc_tx_data_t));
	  pcTxBuffer[PC_TX_BUFFER-1] = '\n';
#if USB_MODE
    p_pcDriver->p_usbDriverInterface.pf_write(pcTxBuffer, PC_TX_BUFFER);
#else
    p_pcDriver->p_usartDriverInterface.pf_write(pcTxBuffer, PC_TX_BUFFER);
#endif
    return 0 ;
}
float pcFPS;
float pcDelta;
#define TEST_NON_CRC 0


int8_t bsp_pc_driver_read(void* p_container,
                          pc_rx_array_t pcRxBuffer,
                          pc_rx_data_t* rxData)

{
    bsp_pc_driver_t* p_pcDriver = p_container;
#ifdef 	DEBUG_MODE
	
	 if (pcRxBuffer[SOF_ADDR] == FRAME_HEADER
            && p_pcDriver->p_crcInterface.pf_verify_crc16(pcRxBuffer, sizeof(pc_rx_data_t)))
    {
		
		memcpy(rxData, pcRxBuffer, sizeof(pc_rx_data_t));


			return 1;
    }	
	

#else 
		static uint32_t pcCRCDWT;
	pcDelta = DWT_GetDeltaT(&pcCRCDWT);
	pcFPS = 1.0f / pcDelta;

    if (pcRxBuffer[SOF_ADDR] == FRAME_HEADER
            && p_pcDriver->p_crcInterface.pf_verify_crc16(pcRxBuffer, sizeof(pc_rx_data_t)))
    {
		
		memcpy(rxData, pcRxBuffer, sizeof(pc_rx_data_t));
		rxData->rx_data.targetYawAngle *= -1;
		rxData->rx_data.shoot_yaw_speed *= -1;

//		rxData->rx_data.shootState = 1;
			return 1;
    }
//		else
//    {
//        rxData->rx_data.fireFlag = 0;

//    }
#if TEST_NON_CRC
		memcpy(rxData, pcRxBuffer, sizeof(pc_rx_data_t));
		rxData->rx_data.targetYawAngle *= -1;
		rxData->rx_data.shoot_yaw_speed *= -1;
	
		return 1;
#endif
    return 0 ;
	
	
	
#endif
}







