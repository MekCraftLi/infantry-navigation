/**
 ******************************************************************************
 * @file	 CyberGear.c
 * @author
 * @version V1.0.0
 * @date    2024/3/14
 * @brief   小米电机控制代码
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#include "arm_math.h"
#include "bsp_CyberGear_driver.h"


/*******************************用户数据定义************************************/

/***********************************接口赋值************************************/
#define P_MIN  -12.56637061435f
#define P_MAX  12.56637061435f
#define V_MIN  -30
#define V_MAX  30
#define KP_MIN 0
#define KP_MAX 500
#define KD_MIN 0
#define KD_MAX 5
#define T_MIN  -12
#define T_MAX  12



static int float_to_uint(float x_float, float x_min, float x_max, int bits) {
    /* Converts a float to an unsigned int, given range and number of bits */
    float span   = x_max - x_min;
    float offset = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}

void unpackIntToBytes(uint8_t* bytes, int32_t data) {
    bytes[0] = (data >> 24) & 0xFF;
    bytes[1] = (data >> 16) & 0xFF;
    bytes[2] = (data >> 8) & 0xFF;
    bytes[3] = data & 0xFF;
}

void BytesToInt(uint8_t* bytes, uint32_t* data) {
    *data = (bytes[0] << 24) | (bytes[1] << 16) | (bytes[2] << 8) | bytes[3];
}





/*
********************************************************************************
*/

/**
 *@brief 电机反馈帧解包 ( 通信类型 2 | 21 )
 *
 * @param extID
 * @param MotorCyberGearRxBuffer
 * @param cyberGearMeasure
 */
void bsp_CyberGear_driver_getInfo(uint32_t extID, uint8_t* MotorCyberGearRxBuffer,
                                  MotorCyberGears_t* cyberGearMeasure) {
    union Rx_exId_uint32 trans_rx;
    trans_rx.aa         = extID;
    Rx_exCanIdInfo exid = trans_rx.exid;


    if (exid.communication_mode == CyberGear_feedbackType) {
        /* 应答电机反馈帧 */
        cyberGearMeasure->UnderVoltageError     = exid.undervoltage_err;
        cyberGearMeasure->OverCurrentError      = exid.overcurrent_err;
        cyberGearMeasure->HighTemperatureError  = exid.hightemperature_err;
        cyberGearMeasure->MagneticEncodingError = exid.magnetic_coding_err;
        cyberGearMeasure->HALLEncodingError     = exid.hall_coding_err;
        cyberGearMeasure->state                 = exid.mode;
        cyberGearMeasure->cyberGearMeasure.mode = exid.mode;
        cyberGearMeasure->cyberGearMeasure.angle_i =
            (MotorCyberGearRxBuffer[0] << 8 | MotorCyberGearRxBuffer[1]) ^ 0x8000;
        cyberGearMeasure->cyberGearMeasure.gyro_i =
            (MotorCyberGearRxBuffer[2] << 8 | MotorCyberGearRxBuffer[3]) ^ 0x8000;

        cyberGearMeasure->cyberGearMeasure.torque_i =
            (MotorCyberGearRxBuffer[4] << 8 | MotorCyberGearRxBuffer[5]) ^ 0x8000;
        cyberGearMeasure->cyberGearMeasure.temperature_i = MotorCyberGearRxBuffer[6] << 8 | MotorCyberGearRxBuffer[7];

        cyberGearMeasure->cyberGearMeasure.angle = -cyberGearMeasure->cyberGearMeasure.angle_i * angle_param;

        cyberGearMeasure->cyberGearMeasure.gyro = -cyberGearMeasure->cyberGearMeasure.gyro_i * spd_param;

        cyberGearMeasure->cyberGearMeasure.torque = -cyberGearMeasure->cyberGearMeasure.torque_i * torque_param;

        cyberGearMeasure->cyberGearMeasure.temp = cyberGearMeasure->cyberGearMeasure.temperature_i * temp_param;
    }

    else if (exid.communication_mode == CyberGear_errType) {
        /* 故障反馈帧 */
        CyberGearErrFeadbackTypeDef errFeadback;
        memcpy(&errFeadback, MotorCyberGearRxBuffer, 8);
        cyberGearMeasure->warning                 = errFeadback.warning;
        cyberGearMeasure->fault.overTemp          = errFeadback.fault.faultBit.overTemp;
        cyberGearMeasure->fault.driveChip         = errFeadback.fault.faultBit.driveChip;
        cyberGearMeasure->fault.underVoltage      = errFeadback.fault.faultBit.underVoltage;
        cyberGearMeasure->fault.overVoltage       = errFeadback.fault.faultBit.overVoltage;
        cyberGearMeasure->fault.phaseBOverCurrent = errFeadback.fault.faultBit.phaseBOverCurrent;
        cyberGearMeasure->fault.phaseCOverCurrent = errFeadback.fault.faultBit.phaseCOverCurrent;
        cyberGearMeasure->fault.encoderNotCali    = errFeadback.fault.faultBit.encoderNotCali;
        cyberGearMeasure->fault.overload          = errFeadback.fault.faultBit.overload;
        cyberGearMeasure->fault.phaseAOverCurrent = errFeadback.fault.faultBit.phaseAOverCurrent;
    }
}

/*
********************************************************************************
*/

/**
 * @brief 运控模式 ( 通信类型 1)
 *
 * @param extID
 * @param MotorCyberGearRxBuffer
 * @param cyberGearMeasure
 */

void bsp_CyberGear_driver_moveCtrl(bsp_CyberGear_driver_t* p_container, uint8_t id, float pos, float spd, float kp,
                                   float kd, float torque) {


    uint16_t pos_i    = float_to_uint(-pos, P_MIN, P_MAX, 16);
    uint16_t spd_i    = float_to_uint(-spd, V_MIN, V_MAX, 16);
    uint16_t kp_i     = float_to_uint(kp, KP_MIN, KP_MAX, 16);
    uint16_t kd_i     = float_to_uint(kd, KD_MIN, KD_MAX, 16);
    uint16_t torque_i = float_to_uint(-torque, T_MIN, T_MAX, 16);

    Tx_exCanIdInfo txCanIdEx;
    union Tx_exId_uint32 trans_tx;
    uint8_t tx_buf[8];

    txCanIdEx.id   = id;
    txCanIdEx.data = torque_i;
    txCanIdEx.mode = CyberGear_moveType;
    txCanIdEx.res  = 0;

    trans_tx.exid = txCanIdEx;

    memset(tx_buf, 0, 8);



    tx_buf[0] = pos_i >> 8;
    tx_buf[1] = pos_i;
    if (tx_buf[0] == 0 && tx_buf[1] == 0) {
        return;
    }
    tx_buf[2] = spd_i >> 8;
    tx_buf[3] = spd_i;
    tx_buf[4] = kp_i >> 8;
    tx_buf[5] = kp_i;
    tx_buf[6] = kd_i >> 8;
    tx_buf[7] = kd_i;

    p_container->p_canDirverInterface.pf_write(trans_tx.aa, tx_buf);
}

/*
********************************************************************************
*/

/**
 * @brief 电机使能运行 ( 通信类型 3 )
 *
 * @param p_container
 * @param id
 * @param master_id
 */
void bsp_CyberGear_driver_enable(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id) {

    if (p_container->p_usartDriverInterface.pf_write == NULL && p_container->p_canDirverInterface.pf_write != NULL) {
        /* 如果CAN通信接口不为空 */
        Tx_exCanIdInfo txCanIdEx;
        union Tx_exId_uint32 trans_tx;
        uint8_t tx_buf[8];

        txCanIdEx.id   = id;
        txCanIdEx.data = master_id;
        txCanIdEx.mode = CyberGear_enType;
        txCanIdEx.res  = 0;
        memset(tx_buf, 0, 8);

        trans_tx.exid = txCanIdEx;
        p_container->p_canDirverInterface.pf_write(trans_tx.aa, tx_buf);
    }
    if (p_container->p_usartDriverInterface.pf_write != NULL && p_container->p_canDirverInterface.pf_write == NULL) {

        /* 如果USART通信接口不为空 */
        CyberGear_tx_array_t cybergear_tx_buf;
        cybergear_tx_buf[0] = CyberGear_enType;
        cybergear_tx_buf[1] = 0X00;
        cybergear_tx_buf[2] = master_id;
        cybergear_tx_buf[3] = id;
        p_container->p_usartDriverInterface.pf_write(cybergear_tx_buf, CyberGear_TX_DATA_NUM);
    }
}

/*
********************************************************************************
*/

/**
 *@brief 电机停止运行 ( 通信类型 4 )
 *
 * @param p_container
 * @param id
 * @param master_id
 */
void bsp_CyberGear_driver_stop(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id) {

    if (p_container->p_usartDriverInterface.pf_write == NULL && p_container->p_canDirverInterface.pf_write != NULL) {
        /* 如果CAN通信接口不为空 */
        Tx_exCanIdInfo txCanIdEx;
        union Tx_exId_uint32 trans_tx;

        txCanIdEx.id   = id;
        txCanIdEx.data = master_id;
        txCanIdEx.mode = CyberGear_stopType;
        txCanIdEx.res  = 0;
        trans_tx.exid  = txCanIdEx;

        uint8_t tx_buf[8] = {0};

        p_container->p_canDirverInterface.pf_write(trans_tx.aa, tx_buf);
    }

    if (p_container->p_usartDriverInterface.pf_write != NULL && p_container->p_canDirverInterface.pf_write == NULL) {

        CyberGear_tx_array_t cybergear_tx_buf;
        cybergear_tx_buf[0] = CyberGear_stopType;
        cybergear_tx_buf[1] = 0X00;
        cybergear_tx_buf[2] = master_id;
        cybergear_tx_buf[3] = id;
        p_container->p_usartDriverInterface.pf_write(cybergear_tx_buf, CyberGear_TX_DATA_NUM);
    }
}

/*
********************************************************************************
*/


/**
 *@brief 设置电机零点 ( 通信类型 6 )
 *
 * @param p_container
 * @param id
 * @param master_id
 */
void bsp_CyberGear_driver_setZero(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id) {
    if (p_container->p_usartDriverInterface.pf_write == NULL && p_container->p_canDirverInterface.pf_write != NULL) {
        /* 如果CAN通信接口不为空 */
        Tx_exCanIdInfo txCanIdEx;
        union Tx_exId_uint32 trans_tx;
        uint8_t tx_buff[8];

        txCanIdEx.id   = id;
        txCanIdEx.data = master_id;
        txCanIdEx.mode = CyberGear_zeroType;
        txCanIdEx.res  = 0;

        trans_tx.exid = txCanIdEx;

        tx_buff[0] = 1;

        p_container->p_canDirverInterface.pf_write(trans_tx.aa, tx_buff);
    }
}


/*
********************************************************************************
*/

/**
 *@brief 读取电机单个参数 ( 通信类型 17 )
 *
 * @param p_container
 * @param id
 * @param master_id
 * @param index
 */
void bsp_CyberGear_driver_paramRead(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id,
                                    uint16_t index) {

    if (p_container->p_usartDriverInterface.pf_write == NULL && p_container->p_canDirverInterface.pf_write != NULL) 
		{
        /* 如果CAN通信接口不为空 */

        Tx_exCanIdInfo txCanIdEx;
        union Tx_exId_uint32 trans_tx;
        uint8_t tx_buff[8];

        txCanIdEx.id   = id;
        txCanIdEx.data = master_id;
        txCanIdEx.mode = CyberGear_readType;
        txCanIdEx.res  = 0;

        trans_tx.exid = txCanIdEx;

        memcpy(tx_buff, &index, 2);

        p_container->p_canDirverInterface.pf_write(trans_tx.aa, tx_buff);
    }

    if (p_container->p_usartDriverInterface.pf_write != NULL && p_container->p_canDirverInterface.pf_write == NULL) 
		{
        /* 如果USART通信接口不为空 */
        CyberGear_tx_array_t cybergear_tx_buf;
        cybergear_tx_buf[0] = CyberGear_readType; // 通信类型 17
        cybergear_tx_buf[1] = 0X00;
        cybergear_tx_buf[2] = master_id;
        cybergear_tx_buf[3] = id;
        memcpy(&cybergear_tx_buf[4], &index, 2);
        p_container->p_usartDriverInterface.pf_write(cybergear_tx_buf, CyberGear_TX_DATA_NUM);
    }
}

/*
********************************************************************************
*/

/**
 * @brief 写入电机单个参数 ( 通信类型 18 )
 *
 * @param p_container
 * @param id
 * @param master_id
 * @param index
 * @param param_ref
 */
void bsp_CyberGear_driver_paramWrite(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id,
                                     uint16_t index, float param_ref) {

    if (p_container->p_usartDriverInterface.pf_write == NULL && p_container->p_canDirverInterface.pf_write != NULL) 
		{
        /* 如果CAN通信接口不为空 */
        Tx_exCanIdInfo txCanIdEx;
        union Tx_exId_uint32 trans_tx;
        uint8_t tx_buff[8] = {0};

        txCanIdEx.id   = id;
        txCanIdEx.data = master_id;
        txCanIdEx.mode = CyberGear_writeType;
        txCanIdEx.res  = 0;

        trans_tx.exid = txCanIdEx;

        memcpy(&tx_buff[0], &index, 2);
        memcpy(&tx_buff[4], &param_ref, 4);

        p_container->p_canDirverInterface.pf_write(trans_tx.aa, tx_buff);
    }

    if (p_container->p_usartDriverInterface.pf_write != NULL && p_container->p_canDirverInterface.pf_write == NULL) 
		{
        /* 如果USART通信接口不为空 */
        CyberGear_tx_array_t cybergear_tx_buf;
        cybergear_tx_buf[0] = CyberGear_writeType; // 通信类型 18
        cybergear_tx_buf[1] = 0X00;
        cybergear_tx_buf[2] = master_id;
        cybergear_tx_buf[3] = id;

        memcpy(&cybergear_tx_buf[4], &index, 2);
        memcpy(&cybergear_tx_buf[8], &param_ref, 4);
        p_container->p_usartDriverInterface.pf_write(cybergear_tx_buf, CyberGear_TX_DATA_NUM);
    }
}

/*
********************************************************************************
*/

/**
 *@brief 设置运行模式
 *
 * @param p_container
 * @param id
 * @param master_id
 * @param runmode
 */
void bsp_CyberGear_driver_runModeSet(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id,
                                     uint8_t runmode) {

    if (p_container->p_usartDriverInterface.pf_write == NULL && p_container->p_canDirverInterface.pf_write != NULL) 
		{
        /* 如果CAN通信接口不为空 */
        Tx_exCanIdInfo txCanIdEx;
        union Tx_exId_uint32 trans_tx;
        uint8_t tx_buf[8];

        txCanIdEx.id   = id;
        txCanIdEx.data = master_id;
        txCanIdEx.mode = CyberGear_writeType;
        txCanIdEx.res  = 0;

        uint16_t index = 0x7005;


        memset(tx_buf, 0, 8);
        memcpy(tx_buf, &index, 2);
        memcpy(tx_buf + 4, &runmode, 1);

        trans_tx.exid = txCanIdEx;
        p_container->p_canDirverInterface.pf_write(trans_tx.aa, tx_buf);
    }

    if (p_container->p_usartDriverInterface.pf_write != NULL && p_container->p_canDirverInterface.pf_write == NULL) {
        /* 如果USART通信接口不为空 */

        CyberGear_tx_array_t cybergear_tx_buf;
        cybergear_tx_buf[0] = CyberGear_writeType; // 通信类型 18
        cybergear_tx_buf[1] = 0X00;
        cybergear_tx_buf[2] = master_id;
        cybergear_tx_buf[3] = id;

        uint16_t cybergear_index = CyberGear_RUN_MODE;
        memcpy(&cybergear_tx_buf[4], &cybergear_index, 2);
        memcpy(&cybergear_tx_buf[8], &runmode, 1);
        p_container->p_usartDriverInterface.pf_write(cybergear_tx_buf, CyberGear_TX_DATA_NUM);
    }
}

/*
********************************************************************************
*/

void bsp_CyberGear_driver_currentSet(struct bsp_CyberGear_driver_t* p_container, uint8_t id, uint16_t master_id,
                                     float current_num) {
    bsp_CyberGear_driver_paramWrite(p_container, id, master_id, CyberGear_IQ_REF, current_num);
}

/*
********************************************************************************
*/

/**
 *@brief CyberGear驱动初始化
 *
 * @param p_container
 * @param pf_can_init
 * @param pf_can_deinit
 * @param pf_can_write
 * @param pf_usart_init
 * @param pf_usart_deinit
 * @param pf_usart_write
 * @return int8_t
 */
int8_t bsp_CyberGear_driver_init(struct bsp_CyberGear_driver_t* p_container, int8_t (*pf_can_init)(void),
                                 int8_t (*pf_can_deinit)(void),

                                 int8_t (*pf_can_write)(uint32_t id, uint8_t* pdata),

                                 int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),

                                 int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size)) {
    // can drive
    /* 串口传输和CAN传输不能同时为空 */
    if ((pf_usart_init == NULL || pf_usart_deinit == NULL || pf_usart_write == NULL) &&
        (pf_can_init == NULL || pf_can_deinit == NULL || pf_can_write == NULL)) {

        return 0;
    }

    p_container->p_usartDriverInterface.pf_init   = pf_usart_init;
    p_container->p_usartDriverInterface.pf_deinit = pf_usart_deinit;
    p_container->p_usartDriverInterface.pf_write  = pf_usart_write;

    p_container->p_canDirverInterface.pf_init   = pf_can_init;
    p_container->p_canDirverInterface.pf_deinit = pf_can_deinit;
    p_container->p_canDirverInterface.pf_write  = pf_can_write;

    // cap drive function
    p_container->pf_enable     = bsp_CyberGear_driver_enable;
    p_container->pf_stop       = bsp_CyberGear_driver_stop;
    p_container->pf_paramRead  = bsp_CyberGear_driver_paramRead;
    p_container->pf_paramWrite = bsp_CyberGear_driver_paramWrite;
    p_container->pf_runModeSet = bsp_CyberGear_driver_runModeSet;
    p_container->pf_currentSet = bsp_CyberGear_driver_currentSet;
    p_container->pf_read       = bsp_CyberGear_driver_getInfo;
    p_container->pf_moveCtrl   = bsp_CyberGear_driver_moveCtrl;
    p_container->pf_setZero    = bsp_CyberGear_driver_setZero;

    // init
    if (pf_usart_init != NULL) {
        p_container->p_usartDriverInterface.pf_init();
    }
    if (pf_can_init != NULL) {

        p_container->p_canDirverInterface.pf_init();
    }
    return 0;
}
