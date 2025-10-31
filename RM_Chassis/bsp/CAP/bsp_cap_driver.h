/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_cap_driver.h
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**					上层文件 bsp_cap_handler提供南向接口:
                                        1.串口驱动
                                        2.crc校验接口
                                        本文件给bsp_cap_handler提供北向接口:
                                        bsp_cap_driver_t
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/
#ifndef __BSP_CAP_DRIVER_H
#define __BSP_CAP_DRIVER_H





/************************************头文件*******************************************/
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>



/************************************宏定义*******************************************/
#define SOF_ADDR         0    // 帧头多项式字节偏移量
#define FRAME_HEADER     0x55 // 帧头多项式
#define LEN_FRAME_HEADER 2    // 帧头长度
#define LEN_FRAME_TAILER 2    // 帧尾CRC16
#define CAP_TX_PACKET    12   // 发送包整包长度
#define CAP_RX_PACKET    13   // 接收包整包长度

#define CAP_RX_BUFFER    18u
#define CAP_TX_BUFFER    13u
/***********************************接口数据声明**************************************/
typedef uint8_t cap_rx_array_t[CAP_RX_PACKET];
typedef uint8_t cap_tx_array_t[CAP_TX_BUFFER];


// 帧头结构体
typedef __packed struct {
    uint8_t sof;  // 帧头多项式
    uint8_t crc8; // CRC8校验码
} frame_header_t;
// 帧尾结构体
typedef __packed struct {
    uint16_t crc16; // CRC16校验码
} frame_tailer_t;

/*------------------------------*/

// 发送数据结构体
typedef __packed struct {
    uint16_t chassis_power;     // 实际功率
    uint8_t limit_power;        // 功率限制
    uint8_t buffer_power;       // 缓冲功率
    uint8_t limit_buffer_power; // 缓冲功率上限
    uint8_t cap_en;             // 电容开关
    uint8_t kill_myself;        // 硬复位
    uint8_t superFlag;          // 飞坡
} tx_use_data_t;



// 接受数据结构体
typedef __packed struct {
    uint16_t cap_power;      // 电容充放电功率，充电为正
    uint16_t chassis_power;  // 底盘实际功率
    uint16_t cap_vot;        // 电容电压
    uint8_t error_flag;      // 错误标志
    uint8_t cap_low_flag;    // 电容低电压标志、不放电
    uint8_t cap_over_normal; // 电容达到最大负载电流
} rx_use_data_t;

/*------------------------------*/

// 发送数据结构体
typedef __packed struct {
    frame_header_t frame_header; // 2
    tx_use_data_t tx_data;       // 8
    frame_tailer_t frame_tailer; // 2
} Cap_tx_data_t;

// 接受包结构体
typedef __packed struct {
    frame_header_t frame_header;
    rx_use_data_t rx_data;
    frame_tailer_t frame_tailer;
} Cap_rx_data_t;

/*------------------------------*/

// Define the related functions about common USART driver
typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
    int8_t (*pf_write)(uint8_t* pdata, uint16_t size);
} bsp_cap_driver_usart_interface_t;

// Define the related functions about CRC driver
typedef struct {
    void (*pf_append_crc8)(uint8_t* pdata, uint16_t size);
    void (*pf_append_crc16)(uint8_t* pdata, uint32_t size);
    uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size);
} bsp_cap_driver_crc_interface_t;


// Define the related functions about CAP in the structure type
typedef struct {
    bsp_cap_driver_usart_interface_t p_usartDriverInterface;
    bsp_cap_driver_crc_interface_t p_crcInterface;

    int8_t (*pf_init)(void* p_container,

                      int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),
                      int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size),

                      void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                      void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                      uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size));

    int8_t (*pf_deinit)(void*);
    int8_t (*pf_write)(void* p_container, Cap_tx_data_t* capTxData, float realPower, uint16_t maxPower,
                       uint16_t realBuffer, uint16_t maxBuffer, uint8_t enFlag, uint8_t killFlag, uint8_t superFlag);

    int8_t (*pf_read)(void* p_container, cap_rx_array_t capRxBuffer, float* p_capPower,float *chassis_power, float* p_voltage,
                      uint8_t* p_errorFlag, uint8_t* p_lowVFlag, uint8_t* p_highVFlag);
} bsp_cap_driver_t;

/***********************************接口函数声明**************************************/

extern int8_t bsp_cap_driver_init(void* p_container,

                                  int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),
                                  int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size),

                                  void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                                  void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                                  uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size));


/*************************************************************************************/



#endif // __BSP_CAP_DRIVER_H
