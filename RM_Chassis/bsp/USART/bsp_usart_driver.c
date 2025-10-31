/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_usart_driver.c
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

#include "bsp_usart_driver.h"



/************************************宏定义*******************************************/




/***********************************数据声明******************************************/



/***********************************函数声明******************************************/



/***********************************全局变量******************************************/



/***********************************函数定义******************************************/





int8_t bsp_usart_DMA_Transmit			 (  UART_HandleTypeDef *huart,
																										uint8_t *pData, 
																										uint16_t bufLen);
int8_t bsp_usart_Transmit(  UART_HandleTypeDef *huart,
                                uint8_t *pData, 
                                uint16_t bufLen);                                                                                                     

int8_t bsp_usart_driver_DMARxInit                 (	UART_HandleTypeDef *huart,
																										uint8_t *pData, 
																										uint16_t bufLen);
int8_t bsp_usart_driver_DMA_IRQHandler            (	void *p_container, 
																										UART_HandleTypeDef *huart,
																										uint8_t *pData,
																										uint16_t bufLen);
int8_t bsp_usart_driver_DMA_RX_DoubleInit        (	UART_HandleTypeDef *huart,
																										uint8_t *pData1,
																										uint8_t *pData2, 
																										uint16_t bufLen);
int8_t bsp_usart_driver_DMA_IRQHandler_double    (	void *p_container,
																										UART_HandleTypeDef *huart,
																										uint8_t *pData1,
																										uint8_t *pData2,
																										uint16_t bufLen);
int8_t bsp_usart_driver_DMA_RX_fullDoubleInit    (	UART_HandleTypeDef *huart,
																										uint8_t *pData1,
																										uint8_t *pData2 ,
																										uint16_t bufLen);
int8_t bsp_usart_driver_DMA_IRQHandler_fulldouble(void *p_container, 
                                                    UART_HandleTypeDef *huart,
                                                    uint8_t *pData1,
                                                    uint8_t *pData2,
                                                    uint16_t bufLen,
                                                    uint16_t Size);

int8_t bsp_usart_driver_init(void *p_container,
	                           int8_t (*pf_intcallback)(uint8_t *pData))
{
    bsp_usart_driver_t *p_usartDriver = p_container; 
    //interuption

    if(pf_intcallback == NULL)
    {   
        return 0;
    }
    p_usartDriver->interuption_interface.pf_intcallback = pf_intcallback;
    
    //bsp_usart_drive
	  p_usartDriver->pf_init = bsp_usart_driver_init;
      p_usartDriver->pf_write_DMA = bsp_usart_DMA_Transmit;
      p_usartDriver->pf_write = bsp_usart_Transmit;
		p_usartDriver->pf_readInit = 		bsp_usart_driver_DMARxInit;
		p_usartDriver->pf_IRQHandler = bsp_usart_driver_DMA_IRQHandler;
		p_usartDriver->pf_readDoubleInit = bsp_usart_driver_DMA_RX_DoubleInit;
		p_usartDriver->pf_doubleIRQHandler = bsp_usart_driver_DMA_IRQHandler_double;
		p_usartDriver->pf_readFullDoubleInit = bsp_usart_driver_DMA_RX_fullDoubleInit;
		p_usartDriver->pf_fulldoubleIRQHandler = bsp_usart_driver_DMA_IRQHandler_fulldouble;
   
		return 0;
}

/***************************串口发送********************************/
extern DMA_HandleTypeDef hdma_usart1_tx;
int8_t bsp_usart_Transmit(  UART_HandleTypeDef *huart,
                                uint8_t *pData, 
                                uint16_t bufLen)
{
    #if 0
     uint16_t Len = bufLen;
     uint8_t rxData[20] = {0};
     memcpy(&rxData,pData,bufLen);

    #endif   
      

      HAL_UART_Transmit(huart,pData,bufLen,0XFFF);
    
	   return 0;
}
int8_t bsp_usart_DMA_Transmit(  UART_HandleTypeDef *huart,
                                uint8_t *pData, 
                                uint16_t bufLen)
{
    #if 0
     uint16_t Len = bufLen;
     uint8_t rxData[20] = {0};
     memcpy(&rxData,pData,bufLen);

    #endif   
      
      while(HAL_DMA_GetState(&hdma_usart1_tx) != HAL_DMA_STATE_READY){;};  
       __HAL_DMA_DISABLE(&hdma_usart1_tx);
	   HAL_UART_Transmit_DMA(huart,pData,bufLen);

    
	   return 0;
}


/***************************串口接收********************************/
int8_t bsp_usart_driver_DMARxInit(   UART_HandleTypeDef *huart,
                                    uint8_t *pData, 
                                    uint16_t bufLen)
{
    __HAL_UART_ENABLE_IT(huart,UART_IT_IDLE);
    HAL_UART_Receive_DMA(huart,pData ,bufLen);  
	return 0;
}

int8_t bsp_usart_driver_DMA_IRQHandler(void *p_container, 
                            UART_HandleTypeDef *huart,
                            uint8_t *pData,
                            uint16_t bufLen)
{
    bsp_usart_driver_t * p_usartDriver = p_container;
   if(__HAL_UART_GET_FLAG(huart,UART_FLAG_IDLE))   //判断是否是空闲中断
   {
           __HAL_UART_CLEAR_IDLEFLAG(huart); //清楚空闲中断标志（否则会一直不断进入中断）
          //失效DMA

        #if 0
         //获取接收数据长度,长度 = 设定长度 - 剩余长度
        uint16_t this_time_rx_len = Size - __HAL_DMA_GET_COUNTER(huart->hdmarx);

         if(this_time_rx_len == USART_DMA_Data->USART_RxTypedef.RxMessage_len){       
            p_usartDriver->interuption_interface->pf_intcallback(pData);     //把接收数据发给接收队列     
          }
       #endif
            p_usartDriver->interuption_interface.pf_intcallback(pData);     //把接收数据发给接收队列
            memset(pData, 0, bufLen);        
            HAL_UART_Receive_DMA(huart,pData, bufLen);      
    }
	 return 0;
}
extern  DMA_HandleTypeDef hdma_usart6_rx;
/**
  * @Data    2021-03-24
  * @brief   串口双缓冲区
  * @param1
  * @return  void
  */
int8_t bsp_usart_driver_DMA_RX_DoubleInit(  UART_HandleTypeDef *huart,
                                            uint8_t *pData1,
                                            uint8_t *pData2, 
                                            uint16_t bufLen)
{
    //使能DMA串口接收
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
    //使能空闲中断
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    //失效DMA
    __HAL_DMA_DISABLE(huart->hdmarx);
    while(huart->hdmarx->Instance->CR & DMA_SxCR_EN){
        __HAL_DMA_DISABLE(huart->hdmarx);
		}
    huart->hdmarx->Instance->PAR = (uint32_t) &(huart->Instance->DR);
    //内存缓冲区1
    huart->hdmarx->Instance->M0AR = (uint32_t)(pData1);
    //内存缓冲区2
    huart->hdmarx->Instance->M1AR = (uint32_t)(pData2);
    //数据长度
    __HAL_DMA_SET_COUNTER(huart->hdmarx, bufLen);
    //使能双缓冲区
    SET_BIT(huart->hdmarx->Instance->CR, DMA_SxCR_DBM);
    //使能DMA
    __HAL_DMA_ENABLE(huart->hdmarx);

	return 0;
}



int8_t bsp_usart_driver_DMA_IRQHandler_double(void *p_container,
                                                UART_HandleTypeDef *huart,
                                                uint8_t *pData1,
                                                uint8_t *pData2,
                                                uint16_t bufLen)
{  
     bsp_usart_driver_t * p_usartDriver = p_container;
   
    if(huart->Instance->SR & UART_FLAG_RXNE){
        __HAL_UART_CLEAR_PEFLAG(huart);
    }
    else if(huart->Instance->SR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);

        if ((huart->hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
        {
            /* Current memory buffer used is Memory 0 */

            //disable DMA
            //失效DMA
            __HAL_DMA_DISABLE(huart->hdmarx);
 
            //重新设定数据长度
            huart->hdmarx->Instance->NDTR = (uint16_t) bufLen ;
            
            //set memory buffer 1
            //设定缓冲区1
            huart->hdmarx->Instance->CR |= DMA_SxCR_CT;

            //使能DMA
            __HAL_DMA_ENABLE(huart->hdmarx);
            
             p_usartDriver->interuption_interface.pf_intcallback(pData1);     //把接收数据发给接收队列 

            memset(pData1,0,bufLen); 
        }
        else
        {
            /* Current memory buffer used is Memory 1 */
            //disable DMA
            //失效DMA
            __HAL_DMA_DISABLE(huart->hdmarx);

                 //reset set_data_lenght
            //重新设定数据长度
            huart->hdmarx->Instance->NDTR =  (uint16_t) bufLen;

            //set memory buffer 0
            //设定缓冲区0
            huart->hdmarx->Instance->CR &= ~(DMA_SxCR_CT);

            //enable DMA
            //使能DMA
            __HAL_DMA_ENABLE(huart->hdmarx);
            
            p_usartDriver->interuption_interface.pf_intcallback(pData2);     //把接收数据发给接收队列 
            memset(pData2,0,bufLen); 
        }
    }

		return 0;
}

int8_t bsp_usart_driver_DMA_RX_fullDoubleInit(  UART_HandleTypeDef *huart,
                                                uint8_t *pData1,
                                                uint8_t *pData2 ,
                                                uint16_t bufLen )
{
    //使能DMA串口接收
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
    //使能空闲中断
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    //失效DMA
    __HAL_DMA_DISABLE(huart->hdmarx);
    while(huart->hdmarx->Instance->CR & DMA_SxCR_EN){
        __HAL_DMA_DISABLE(huart->hdmarx);
		}
    huart->hdmarx->Instance->PAR = (uint32_t) &(huart->Instance->DR);
    //内存缓冲区1
    huart->hdmarx->Instance->M0AR = (uint32_t)(pData1);
    //内存缓冲区2
    huart->hdmarx->Instance->M1AR = (uint32_t)(pData2);
    //数据长度
    __HAL_DMA_SET_COUNTER(huart->hdmarx, bufLen);
    //使能双缓冲区
    SET_BIT(huart->hdmarx->Instance->CR, DMA_SxCR_DBM);
    //使能DMA
    __HAL_DMA_ENABLE(huart->hdmarx);
		return 0;
}

int8_t bsp_usart_driver_DMA_IRQHandler_fulldouble(void *p_container, 
                                                    UART_HandleTypeDef *huart,
                                                    uint8_t *pData1,
                                                    uint8_t *pData2,
                                                    uint16_t bufLen,
                                                    uint16_t Size)
{ 
    bsp_usart_driver_t * p_usartDriver = p_container;
    
    if(huart->Instance->SR & UART_FLAG_RXNE){
        __HAL_UART_CLEAR_PEFLAG(huart);
    }
    else if(huart->Instance->SR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);

        if ((huart->hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
        {
            /* Current memory buffer used is Memory 0 */

            //disable DMA
            //失效DMA
            __HAL_DMA_DISABLE(huart->hdmarx);
            
           uint16_t this_time_rx_len = bufLen- __HAL_DMA_GET_COUNTER(huart->hdmarx);

            //重新设定数据长度
            huart->hdmarx->Instance->NDTR = (uint16_t) bufLen ;
            
            //set memory buffer 1
            //设定缓冲区1
            huart->hdmarx->Instance->CR |= DMA_SxCR_CT;

            //使能DMA
            __HAL_DMA_ENABLE(huart->hdmarx);
            if(this_time_rx_len == Size || Size == 0){
                
                p_usartDriver->interuption_interface.pf_intcallback(pData1);     //把接收数据发给接收队列 
            }
                memset(pData1,0,bufLen); 
      }
        else
        {
            /* Current memory buffer used is Memory 1 */
            //disable DMA
            //失效DMA
            __HAL_DMA_DISABLE(huart->hdmarx);
             uint16_t this_time_rx_len = bufLen - __HAL_DMA_GET_COUNTER(huart->hdmarx);
             
            //重新设定数据长度
            huart->hdmarx->Instance->NDTR =  (uint16_t) bufLen;

            //set memory buffer 0
            //设定缓冲区0
            huart->hdmarx->Instance->CR &= ~(DMA_SxCR_CT);

            //enable DMA
            //使能DMA
            __HAL_DMA_ENABLE(huart->hdmarx);
            if(this_time_rx_len == Size || Size == 0){
                p_usartDriver->interuption_interface.pf_intcallback(pData2);     //把接收数据发给接收队列 
            }
              memset(pData2,0,bufLen);           
        }
    }
  

    
		return 0;
}

