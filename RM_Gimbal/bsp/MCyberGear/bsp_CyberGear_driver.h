/**
 ******************************************************************************
 * @file	 CyberGear.h
 * @author
 * @version V1.0.0
 * @date    2024/3/14
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef __BSP_CYBERGEAR_DRIVER_H
#define __BSP_CYBERGEAR_DRIVER_H
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MotorCyberGear_ID        127u
#define MotorCyberGear_MASTER_ID 0u

#define CyberGear_CAN_ID         0x7F
#define CyberGear_CAN_MASTER_ID  0x00

#define CyberGear_RX_DATA_NUM    12u
#define CyberGear_TX_DATA_NUM    12u
#define CyberGear_RX_BUF_NUM     24u

#define CyberGear_RUN_MODE       0X7005
#define CyberGear_IQ_REF         0x7006
enum {
    CyberGear_moveType     = 1,
    CyberGear_feedbackType = 2,
    CyberGear_enType       = 3,
    CyberGear_stopType     = 4,
    CyberGear_readType     = 17,
    CyberGear_zeroType     = 6,
    CyberGear_writeType    = 18,
    CyberGear_errType      = 21,
};

#define angle_param  0.0003835069007
#define spd_param    0.0009155552843
#define torque_param 0.0003662221137
#define temp_param   0.1

typedef uint8_t CyberGear_rx_array_t[CyberGear_RX_BUF_NUM];
typedef uint8_t CyberGear_tx_array_t[CyberGear_TX_DATA_NUM];
typedef enum {
    move_mode     = 0,
    position_mode = 1,
    speed_mode    = 2,
    current_mode  = 3,
} cybergear_mode; // 电机模式

typedef struct {
    uint32_t id   : 8;
    uint32_t data : 16; // 24bits
    uint32_t mode : 5;  // 29bits
    uint32_t res  : 3;
} Tx_exCanIdInfo;

union Tx_exId_uint32 {
    Tx_exCanIdInfo exid;
    uint32_t aa;
};

typedef struct {
    uint32_t id                  : 8; // 主机idbit0~7
    uint32_t motor_CanId         : 8; // 电机IDbit8~15
    uint32_t undervoltage_err    : 1; // 欠压故障bit16
    uint32_t overcurrent_err     : 1; // 过流故障bit17
    uint32_t hightemperature_err : 1; // 高温故障bit18
    uint32_t magnetic_coding_err : 1; // 磁编码故障bit19
    uint32_t hall_coding_err     : 1; // 霍尔编码故障bit20
    uint32_t undef               : 1; // 未标定bit21
    uint32_t mode                : 2; // bit22~23模式状态
    uint32_t communication_mode  : 5; // bit28~bit24通信方式标识
    uint32_t res                 : 3; // 预留3位
} Rx_exCanIdInfo;

union Rx_exId_uint32 {
    Rx_exCanIdInfo exid;
    uint32_t aa;
};

typedef struct {
    uint8_t mode : 2;
    int16_t angle_i;
    int16_t gyro_i;
    int16_t torque_i;
    int16_t temperature_i;
    float angle;
    float gyro;
    float torque;
    float temp;

} CyberGear_measure_t;

typedef struct {
    uint32_t overTemp          : 1;
    uint32_t driveChip         : 1;
    uint32_t underVoltage      : 1;
    uint32_t overVoltage       : 1;
    uint32_t phaseBOverCurrent : 1;
    uint32_t phaseCOverCurrent : 1;
    uint32_t encoderNotCali    : 1;
    uint32_t overload          : 8;
    uint32_t phaseAOverCurrent : 1;
} CyberGearErrFeadbackFaultTypeDef;

typedef union {
    uint32_t faultByte;
    CyberGearErrFeadbackFaultTypeDef faultBit;
} CyberGearErrFeadbackFaultUnion;

typedef struct {
    CyberGearErrFeadbackFaultUnion fault;
    uint32_t warning;
} CyberGearErrFeadbackTypeDef;



typedef struct {
    uint16_t index;
    uint8_t param_one;
    uint32_t error                 : 1;
    uint32_t HALLEncodingError     : 1;
    uint32_t MagneticEncodingError : 1;
    uint32_t HighTemperatureError  : 1;
    uint32_t OverCurrentError      : 1;
    uint32_t UnderVoltageError     : 1;
    uint32_t state                 : 2;
    CyberGear_measure_t cyberGearMeasure;

    uint8_t warning;
    CyberGearErrFeadbackFaultTypeDef fault;

    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} MotorCyberGears_t;

typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
    int8_t (*pf_write)(uint32_t ExId, uint8_t* data);
} bsp_CyberGear_driver_can_interface_t;

typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
    int8_t (*pf_write)(uint8_t* pdata, uint16_t size);
} bsp_CyberGear_driver_usart_interface_t;

typedef struct bsp_CyberGear_driver_t {
    bsp_CyberGear_driver_can_interface_t p_canDirverInterface;
    bsp_CyberGear_driver_usart_interface_t p_usartDriverInterface;
    void (*pf_enable)(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id);
    void (*pf_stop)(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id);
    void (*pf_paramRead)(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id, uint16_t index);
    void (*pf_paramWrite)(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id, uint16_t index,
                          float param_ref);
    void (*pf_runModeSet)(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id, uint8_t runmode);
    void (*pf_currentSet)(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id,
                          float current_num);
    void (*pf_read)(uint32_t extID, uint8_t* MotorCyberGearRxBuffer, MotorCyberGears_t* MotorCyberGears);
    void (*pf_moveCtrl)(struct bsp_CyberGear_driver_t* p_container, uint8_t id, float pos, float spd, float kp,
                        float kd, float torque);
    void (*pf_setZero)(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id);
} bsp_CyberGear_driver_t;

extern int8_t bsp_CyberGear_driver_init(struct bsp_CyberGear_driver_t* p_container, int8_t (*pf_can_init)(void),
                                        int8_t (*pf_can_deinit)(void),

                                        int8_t (*pf_can_write)(uint32_t id, uint8_t* pdata),

                                        int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),

                                        int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size));
#endif
