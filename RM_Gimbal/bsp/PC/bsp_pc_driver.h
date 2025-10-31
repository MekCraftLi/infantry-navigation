/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_pc_driver.h
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**					上层文件 bsp_pc_handler提供南向接口:
                                        1.串口驱动
                                        2.crc校验接口
                                        本文件给bsp_pc_handler提供北向接口:
                                        bsp_pc_driver_t
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/
#ifndef __BSP_PC_DRIVER_H
#define __BSP_PC_DRIVER_H

/************************************头文件*******************************************/
#include "init.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>




/************************************宏定义*******************************************/
#define SOF_ADDR         0    // 帧头多项式字节偏移量
#define FRAME_HEADER     0xA5 // 帧头多项式
#define LEN_FRAME_HEADER 2    // 帧头长度
#define LEN_FRAME_TAILER 2    // 帧尾CRC16


#ifdef DEBUG_MODE
#define PC_RX_BUFFER     15u
#else
#define PC_RX_BUFFER     31u
#endif


#define PC_TX_BUFFER     23u
/***********************************接口数据声明**************************************/
typedef uint8_t pc_rx_array_t[PC_RX_BUFFER];
typedef uint8_t pc_tx_array_t[PC_TX_BUFFER];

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
typedef enum {
    carState = 0, // 打车
    outpostState, // 前哨站
    smallFuState, // 小符
    bigFuState,   // 大符
} PCState_e;

typedef enum {
    continueShootState = 0,
    singleShootState,
} PCShootState_e;

// 发送数据结构体
typedef __packed struct {
    __packed float realYawAngle;   // 当前云台yaw角度
    __packed float realPitchAngle; // 当前云台pitch角
    __packed float speed;
    __packed float direction;
    __packed uint8_t singleBulletDelay;   // 发弹延迟
    __packed uint8_t PC_state   : 5; // 当前状态，自瞄-打符
    __packed uint8_t stopLog    : 1; // PC停止记录日志
    __packed uint8_t enFlag     : 1; // 自瞄开关
    __packed uint8_t enemyColor : 1; // 敌方颜色

    //	__packed uint8_t fre :3;     // 发射频率

} tx_use_data_t;

#ifdef DEBUG_MODE

typedef __packed struct {

	__packed float vx;
	__packed float vy;
	__packed float wz;
} rx_use_data_t;


#else

// 接受数据结构体
typedef __packed struct {
    __packed float targetYawAngle;  // 目标yaw角度
    __packed float shoot_yaw_speed; // 2ms后yaw角度

    __packed float accelYaw;         // Yaw轴加速度
    __packed float targetPitchAngle; // 目标pitch角度
    __packed float pitchSpeed;       // pitch轴速度
    __packed float pitchAccel;       // pitch轴加速度
    __packed uint8_t fireFlag   : 1; // 开火标志
    __packed uint8_t shootState : 1; // 单发标志 1是单发 0是连发
    __packed uint8_t enemy_id   : 6; // 敌方ID
	__packed uint8_t accuray;        // 准确度
} rx_use_data_t;

#endif
//
/*------------------------------*/

// 发送数据结构体
typedef __packed struct {
    __packed frame_header_t frame_header; // 2
    __packed tx_use_data_t tx_data;       // 26
    __packed frame_tailer_t frame_tailer; // 2
} pc_tx_data_t;

// 接受包结构体
typedef __packed struct {
    __packed frame_header_t frame_header;
    __packed rx_use_data_t rx_data;
    __packed frame_tailer_t frame_tailer;
} pc_rx_data_t;

/*------------------------------*/

// Define the related functions about common USART driver
typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
    int8_t (*pf_write)(uint8_t* pdata, uint16_t size);
} bsp_pc_driver_usart_interface_t;

typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
    int8_t (*pf_write)(uint8_t* pdata, uint16_t size);
} bsp_pc_driver_usb_interface_t;

// Define the related functions about CRC driver
typedef struct {
    void (*pf_append_crc8)(uint8_t* pdata, uint16_t size);
    void (*pf_append_crc16)(uint8_t* pdata, uint32_t size);
    uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size);
} bsp_pc_driver_crc_interface_t;

// Define the related functions about pc in the structure type
typedef struct {
    bsp_pc_driver_usart_interface_t p_usartDriverInterface;
    bsp_pc_driver_usb_interface_t p_usbDriverInterface;
    bsp_pc_driver_crc_interface_t p_crcInterface;

    int8_t (*pf_init)(void* p_container,

                      int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),
                      int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size),

                      void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                      void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                      uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size));

    int8_t (*pf_deinit)(void*);
    int8_t (*pf_write)(void* p_container, pc_tx_data_t* txData, float realPitchAngle, float realYawSpeed,
                       PCState_e PC_state, uint8_t enFlag, uint8_t enemyColor, uint8_t singleBulletDelay, uint8_t stopLog,
                       float, float);
    int8_t (*pf_read)(void* p_container, pc_rx_array_t pcRxBuffer, pc_rx_data_t* rxData);
} bsp_pc_driver_t;

/***********************************接口函数声明**************************************/

extern int8_t bsp_pc_driver_init(void* p_container,
#if USB_MODE
                                 int8_t (*pf_usb_init)(void), int8_t (*pf_usb_deinit)(void),
                                 int8_t (*pf_usb_write)(uint8_t* pdata, uint16_t size),
#else

                                 int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),
                                 int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size),
#endif // USB_MODE

                                 void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                                 void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                                 uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size));

/*************************************************************************************/

#endif // __BSP_pc_DRIVER_H
