/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_M6020_driver.h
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
#ifndef __BSP_DJIMOTOR_DRIVER_H
#define __BSP_DJIMOTOR_DRIVER_H



/************************************头文件*******************************************/
#include "init.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/************************************宏定义*******************************************/
#define DJIMotors_HALF_ECD_RANGE 4096
#define DJIMotors_ECD_RANGE      8191
// 电机编码值转化成角度值（2*PI/8192）
#define DJIMotors_ECD_TO_RAD     0.000766990394f

// rpm(转/分)转化为 弧度制/s (2PI/60)
#define DJIMotors_RPM_TO_RAD     0.104719755119659774f

#define DJIMotors_TX_ID_LOW      0X200
#define DJIMotors_TX_ID_HIGH     0X1FF

#define M6020s_TX_ID_LOW         0X1FF
#define M6020s_TX_ID_HIGH        0X2FF

// M6020 减速比
#define M6020s_RATIO             1.0f


#define M6020s_MAXSPEED_RPM      320
#define M6020s_TORQUE_N_A        741 // mN.m/A
// M3508 减速比
#if CHASSIS == OMNI_CHASSIS_NEO
#define M3508s_RATIO 15.76470588235294118f
#else
#define M3508s_RATIO 13.733f
#endif


#define M3508s_MAXSPEED_RPM 469
#define M3508s_TORQUE_N_A   0.3f // N.m/A
#define M3508s_MAXCURRENT   16384
#define M3508s_MAXCURRENT_A 20

// M2006 减速比
#define M2006s_RATIO        36.0f

/***********************************接口数据声明**************************************/
typedef uint8_t DJIMotor_rx_array_t[8];
typedef uint8_t DJIMotor_tx_array_t[8];

typedef struct {
    uint16_t last_ecd;
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t current;
    uint8_t temperate;

    float speedRadianS;
    float realAngle;

    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} DJIMotors_measure_t;

// Define the related functions about common USART driver
typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
    int8_t (*pf_write)(void*, uint32_t id_type, uint32_t id, uint8_t* pdata);
} bsp_DJIMotor_driver_can_interface_t;

typedef struct bsp_DJIMotor_driver_t {
    bsp_DJIMotor_driver_can_interface_t p_canDriverInterface;
    int8_t (*pf_write)(struct bsp_DJIMotor_driver_t* p_container, void* hcan, uint32_t id_type, uint32_t id,
                       int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);

    int8_t (*pf_read)(uint8_t* DJIMotorRxBuffer, DJIMotors_measure_t* DJIMotor_measure, float DJIMotors_ratio,
                      uint8_t AngleEnableFlag);
} bsp_DJIMotor_driver_t;


/***********************************接口函数声明**************************************/
int8_t bsp_DJIMotor_driver_init(struct bsp_DJIMotor_driver_t* p_container,

                                int8_t (*pf_can_init)(void), int8_t (*pf_can_deinit)(void),
                                int8_t (*pf_can_write)(void*, uint32_t id_type, uint32_t id, uint8_t* pdata),

                                void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                                void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                                uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size));


/*************************************************************************************/



#endif // __BSP_M6020_DRIVER_H
