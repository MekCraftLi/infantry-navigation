/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_can_handler.c
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-10
** @note:
**------------------------------------------------------------------------------
** @copyright:
*******************************************************************************/



/************************************头文件*************************************/
#include "QuaternionEKF.h"
#include "bsp_can_handler.h"
#include "bsp_dwt.h"
#include "init.h"
#include "protocol.h"
#include <math.h>




/************************************宏定义*************************************/
#define CAN_QUEUE_MAX_TX 16
#define CAN_QUEUE_MAX_RX 32

#define CAN_TASK_PRIO_TX osPriorityAboveNormal // 优先级
#define CAN_STK_SIZE_TX  192                   // 任务堆栈大小
#define CAN_TASK_PRIO_RX osPriorityAboveNormal // 优先级
#define CAN_STK_SIZE_RX  192                   // 任务堆栈大小
/***********************************数据声明************************************/
static bsp_can_driver_t bsp_can_driver;
static bsp_DJIMotor_driver_t DJIMotor_driver;

static uint32_t DWT_CNT_txThread;
static uint32_t DWT_CNT_rxThread;
/***********************************函数声明************************************/
int8_t can_handler_init(void);
int8_t bsp_can_handler_CAN1_setM6020sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);
int8_t bsp_can_handler_CAN2_setM6020sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);
int8_t bsp_can_handler_CAN1_setM3508sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);
int8_t bsp_can_handler_CAN2_setM3508sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data);

int8_t bsp_can_handler_CAN2_SendShoot(uint16_t shootHeatLimit, uint16_t shootHeat, uint16_t shootCool,
                                      uint8_t small_big_FU, uint8_t shootEnFlag,uint8_t robotID) ;

void bsp_can_handler_getRemoteCommandFromGimbal(uint8_t* Buffer, bsp_can_handler_t* can_handler);
void bsp_can_handler_onlineCheck(void);
void bsp_can_handler_getFlagFromGimbal(uint8_t* Buffer, bsp_can_handler_t* can_handler);
void bsp_can_handler_powerDataUnpack(uint8_t* Buffer, bsp_can_handler_t* can_handler);
inline void bspCanHandlerGetMotionCommand(uint8_t* Buffer, bsp_can_handler_t* can_handler);

/***********************************全局变量************************************/
bsp_can_handler_t can_handler = {
    .initFlag       = false,
    .lock           = NULL,
    .txQueueHandle  = NULL,
    .rxQueueHandle  = NULL,
    .txThreadHandle = NULL,
    .rxThreadHandle = NULL,
};




/***********************************函数定义************************************/
/**
 * @brief CAN1发送M6020电流
 */
int8_t bsp_can_handler_CAN1_setM6020sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data) {

    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan1, CAN_ID_STD, M6020s_TX_ID_LOW, M1_data, M2_data, M3_data,
                             M4_data);
    return 0;
}
/**
 * @brief CAN2发送M6020电流
 */
int8_t bsp_can_handler_CAN2_setM6020sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data) {

    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan2, CAN_ID_STD, M6020s_TX_ID_LOW, M1_data, M2_data, M3_data,
                             M4_data);
    return 0;
}
/*
************************************************************************************************************************
*/
/**
 *@brief CAN2发送M3508电流
 *
 * @param M1_data
 * @param M2_data
 * @param M3_data
 * @param M4_data
 * @return int8_t
 */
int8_t bsp_can_handler_CAN2_setM3508sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data) {

    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan2, CAN_ID_STD, DJIMotors_TX_ID_LOW, M1_data, M2_data, M3_data,
                             M4_data);
    return 0;
}
/*
************************************************************************************************************************
*/

/**
 *@brief CAN1发送M3508电流
 *
 * @param M1_data
 * @param M2_data
 * @param M3_data
 * @param M4_data
 * @return int8_t
 */
int8_t bsp_can_handler_CAN1_setM3508sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data) {
    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan1, CAN_ID_STD, DJIMotors_TX_ID_LOW, M1_data, M2_data, M3_data,
                             M4_data);
    return 0;
}


/*
************************************************************************************************************************
*/

int8_t bsp_can_handler_CAN2_SendShoot(uint16_t shootHeatLimit, uint16_t shootHeat, uint16_t shootCool,
                                      uint8_t small_big_FU, uint8_t shootEnFlag,uint8_t robotID) 
{
    if (can_handler.initFlag == false) {

        // 打印

        // return NRF_ERROR_INVALID_STATE;
    }

    if (can_handler.txQueueHandle != NULL) {

        can_TxMess_t can_TxMess;
        can_TxMess.hcan        = &hcan2;
        can_TxMess.id          = SendRobot_ID;
        can_TxMess.id_type     = CAN_ID_STD;

        can_TxMess.Txbuffer[0] = shootHeatLimit >> 8; // 枪口热量上限
        can_TxMess.Txbuffer[1] = shootHeatLimit;
        can_TxMess.Txbuffer[2] = shootHeat >> 8; // 枪口热量
        can_TxMess.Txbuffer[3] = shootHeat;
        can_TxMess.Txbuffer[4] = shootCool >> 8; // 枪口每秒热却值
        can_TxMess.Txbuffer[5] = shootCool;
        can_TxMess.Txbuffer[6] = small_big_FU << 1 | shootEnFlag ;

        if (robotID > 50)               // 机器人蓝色
            can_TxMess.Txbuffer[7] = 1; // 红色

        else
            can_TxMess.Txbuffer[7] = 0; // 蓝色

        if (pdPASS != xQueueSend(can_handler.txQueueHandle, (void*)&can_TxMess, (TickType_t)0)) {

            //  ret = NRF_ERROR_RESOURCES;
        }
    }

    return 0;
}


// 发子弹后发送
int8_t bsp_can_handler_CAN2_SendFireSpeed(float fire_speed, uint8_t shoot_fre) {
    if (can_handler.initFlag == false) {

        // 打印

        // return NRF_ERROR_INVALID_STATE;
    }

    if (can_handler.txQueueHandle != NULL) {

        can_TxMess_t can_TxMess;
        can_TxMess.hcan    = &hcan2;
        can_TxMess.id      = SendSpeed_ID;
        can_TxMess.id_type = CAN_ID_STD;
        fire_speed_t u_fireSpeed;
        u_fireSpeed.fire_speed_value = fire_speed;
        can_TxMess.Txbuffer[0]       = u_fireSpeed.fire_speed_tx[0];
        can_TxMess.Txbuffer[1]       = u_fireSpeed.fire_speed_tx[1];
        can_TxMess.Txbuffer[2]       = u_fireSpeed.fire_speed_tx[2];
        can_TxMess.Txbuffer[3]       = u_fireSpeed.fire_speed_tx[3];
        can_TxMess.Txbuffer[4]       = shoot_fre; // 弹丸射速（单位：Hz）
        if (pdPASS != xQueueSend(can_handler.txQueueHandle, (void*)&can_TxMess, (TickType_t)0)) {

            //  ret = NRF_ERROR_RESOURCES;
        }
    }

    return 0;
}

/**
 *@brief CAN2发送底盘数据
 *
 * @param wz
 * @param chassisMode
 */
void bsp_can_handler_CAN2_SendChassisData(float wz, uint8_t chassisMode, float speedX, float speedY) {
    if (can_handler.initFlag == false) {

        // 打印

        // return NRF_ERROR_INVALID_STATE;
    } else {
        if (can_handler.txQueueHandle != NULL) {
            can_TxMess_t can_TxMess;
            can_TxMess.hcan    = &hcan2;
            can_TxMess.id      = SendChassisData_ID;
            can_TxMess.id_type = CAN_ID_STD;

            ChassisDataTypeDef chassisData;
            chassisData.wz          = wz * 100;
					
            chassisData.chassisMode = chassisMode;
			chassisData.speedX = speedX * 1000;
			chassisData.speedY = speedY * 1000;


            memcpy(&can_TxMess.Txbuffer, &chassisData, sizeof(ChassisDataTypeDef));

            if (pdPASS != xQueueSend(can_handler.txQueueHandle, (void*)&can_TxMess, (TickType_t)0)) {

                //  ret = NRF_ERROR_RESOURCES;
            }
        }
    }
}

/*
************************************************************************************************************************
*/

/*
************************************************************************************************************************
*/

/**
 *@brief CAN发送线程
 *
 * @param argument
 */
static void Can_txThread(void* argument) {
    BaseType_t xResult;
    bsp_can_handler_t* handler = (bsp_can_handler_t*)argument;
    can_TxMess_t can_TxQueue;

    while (1) {
        // 打印（Cap_txThread working）

        // 挂起多少秒

        // 1.喂狗


        // 2.获取消息队列
        xResult = xQueueReceive(handler->txQueueHandle, &can_TxQueue,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {

            // 3.发送消息
            bsp_can_driver.pf_write((void*)can_TxQueue.hcan, can_TxQueue.id_type, can_TxQueue.id, can_TxQueue.Txbuffer,
                                    8);
            handler->txQueneLen_wait  = uxQueueMessagesWaiting(handler->txQueueHandle);
            handler->txQueneLen_idle  = uxQueueSpacesAvailable(handler->txQueueHandle);
            handler->runTime_txThread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        }
    }
}

/*
************************************************************************************************************************
*/
/**
 *@brief CAN通信接收处理线程
 *
 * @param argument
 */
#if CHASSIS == OMNI_CHASSIS_NEO
static void Can_rxThread(void* argument) {
    BaseType_t xResult;
    bsp_can_handler_t* handler = (bsp_can_handler_t*)argument;
    Can_rx_Data_t can_rxQueue;

    while (1) {
        // 获取消息队列
        xResult = xQueueReceive(handler->rxQueueHandle, &can_rxQueue,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {

            uint16_t ID = 0;

            // 对消息进行处理
            if (can_rxQueue.Canx == &hcan1) {
                switch (can_rxQueue.CAN_RxHeader.StdId) {

                    case M3508_ID_1:
                    case M3508_ID_2:
                    case M3508_ID_3:
                    case M3508_ID_4:

                    {
                        ID = can_rxQueue.CAN_RxHeader.StdId - M3508_ID_1;
                        DJIMotor_driver.pf_read(can_rxQueue.RxBuffer, &handler->g_M3508s[ID], M3508s_RATIO, 0);

                        break;
                    }
                }

                // 帧率统计，数据更新标志位
                handler->g_check[0].InfoUpdateFrame++;
                handler->g_check[0].InfoUpdateFlag = 1;

            } else if (can_rxQueue.Canx == &hcan2) {
                switch (can_rxQueue.CAN_RxHeader.StdId) {
                    case M6020_ID_5: {
                        ID = can_rxQueue.CAN_RxHeader.StdId - M6020_ID_1;
                        DJIMotor_driver.pf_read(can_rxQueue.RxBuffer, &handler->g_M6020s[ID], M6020s_RATIO, 1);
                        break;
                    }

                    case ReadFlag_ID: {
                        bsp_can_handler_getFlagFromGimbal(can_rxQueue.RxBuffer, handler);
                        break;
                    }
                    case ReadRemote_ID: {
                        xQueueOverwrite(can_handler.can2RemoteQueueHandle, can_rxQueue.RxBuffer);
                        break;
                    }
                }

                // 帧率统计，数据更新标志位
                handler->g_check[1].InfoUpdateFrame++;
                handler->g_check[1].InfoUpdateFlag = 1;
            }
            //}

            // xSemaphoreGive(handler->lock);
            handler->rxQueneLen_wait  = uxQueueMessagesWaiting(handler->rxQueueHandle);
            handler->rxQueneLen_idle  = uxQueueSpacesAvailable(handler->rxQueueHandle);

            handler->runTime_rxThread = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
        }
    }
}
#else
static void Can_rxThread(void* argument) {
    BaseType_t xResult;
    bsp_can_handler_t* handler = (bsp_can_handler_t*)argument;
    Can_rx_Data_t can_rxQueue;

    while (1) {
        // 获取消息队列
        xResult = xQueueReceive(handler->rxQueueHandle, &can_rxQueue,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {

            uint16_t ID = 0;

            // 对消息进行处理
            if (can_rxQueue.Canx == &hcan1) {
                switch (can_rxQueue.CAN_RxHeader.StdId) {
                    case M3508_ID_1:
                    case M3508_ID_4:
                    case M3508_ID_2:
                    case M3508_ID_3: {
                        ID = can_rxQueue.CAN_RxHeader.StdId - M3508_ID_1;
                        DJIMotor_driver.pf_read(can_rxQueue.RxBuffer, &handler->g_M3508s[ID], M3508s_RATIO, 0);
                        break;
                    }
                    case M6020_ID_1:
                    case M6020_ID_2:
                    case M6020_ID_3:
                    case M6020_ID_4:

                    {
                        ID = can_rxQueue.CAN_RxHeader.StdId - M6020_ID_1;
                        DJIMotor_driver.pf_read(can_rxQueue.RxBuffer, &handler->g_M6020s[ID], M6020s_RATIO, 1);
                        break;
                    }
                }

                // 帧率统计，数据更新标志位
                handler->g_check[0].InfoUpdateFrame++;
                handler->g_check[0].InfoUpdateFlag = 1;

            }

            else if (can_rxQueue.Canx == &hcan2) {
                switch (can_rxQueue.CAN_RxHeader.StdId) {
					
					case Test_ID: {
						bspCanHandlerGetMotionCommand(can_rxQueue.RxBuffer, handler);
						break;
					}
                    case M6020_ID_5:

                    {
                        ID = can_rxQueue.CAN_RxHeader.StdId - M6020_ID_1;
                        DJIMotor_driver.pf_read(can_rxQueue.RxBuffer, &handler->g_M6020s[ID], M6020s_RATIO, 1);
                        break;
                    }
                    case ReadFlag_ID: {
                        bsp_can_handler_getFlagFromGimbal(can_rxQueue.RxBuffer, handler);
                        break;
                    }
                    case ReadRemote_ID: {
                        xQueueOverwrite(can_handler.can2RemoteQueueHandle, can_rxQueue.RxBuffer);
                        break;
                    }

                }

                // 帧率统计，数据更新标志位
                handler->g_check[1].InfoUpdateFrame++;
                handler->g_check[1].InfoUpdateFlag = 1;
            }
            //}

            // xSemaphoreGive(handler->lock);
            handler->rxQueneLen_wait  = uxQueueMessagesWaiting(handler->rxQueueHandle);
            handler->rxQueneLen_idle  = uxQueueSpacesAvailable(handler->rxQueueHandle);

            handler->runTime_rxThread = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
        }
    }
}
#endif
/*
************************************************************************************************************************
*/
/**
 *@brief CAN初始化
 */
int8_t bsp_can_driver_send(Can_rx_Data_t* pData) {
    if (can_handler.initFlag == false) {

        // 打印
        return 0;
    }

    if (can_handler.rxQueueHandle != NULL) {

        if (pdPASS != xQueueSendToBackFromISR(can_handler.rxQueueHandle, (void*)pData, 0)) {

            return 0;
        }
    }

    return 1;
}
/*
************************************************************************************************************************
*/

/**
 *@brief CAN发送大疆电机数据
 *
 * @param hcan
 * @param id_type
 * @param id
 * @param pdata
 * @return int8_t
 */
int8_t bsp_can_handler_DJIMotorDriverSend(void* hcan, uint32_t id_type, uint32_t id, uint8_t* pdata) {

    if (can_handler.initFlag == false) {

        // 打印

        // return NRF_ERROR_INVALID_STATE;
    }

    if (can_handler.txQueueHandle != NULL) {
        can_TxMess_t can_TxMess;
        can_TxMess.hcan    = hcan;
        can_TxMess.id_type = id_type;
        can_TxMess.id      = id;
        memcpy(&can_TxMess.Txbuffer, pdata, 8);

        if (pdPASS != xQueueSend(can_handler.txQueueHandle, (void*)&can_TxMess, (TickType_t)0)) {

            //  ret = NRF_ERROR_RESOURCES;
        }
    }

    return 0;
}

int8_t bsp_can_handler_motorInit() { return 0; }

int8_t bsp_can_handler_motorDeinit() { return 0; }


/*
************************************************************************************************************************
*/

/**
 *@brief CAN初始化
 *
 * @return int8_t
 */

int8_t bsp_can_handler_init(void) {
    if (false != can_handler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */
    can_handler.lock = xSemaphoreCreateMutex();

    if (!can_handler.lock) {
        // can't create mutex
        return 0;
    }

    /* 2,Init  queue                            */
    can_handler.txQueueHandle         = xQueueCreate(CAN_QUEUE_MAX_TX, sizeof(can_TxMess_t));
    can_handler.rxQueueHandle         = xQueueCreate(CAN_QUEUE_MAX_RX, sizeof(Can_rx_Data_t));
    can_handler.can2RemoteQueueHandle = xQueueCreate(1, sizeof(int[8]));

    if (!can_handler.txQueueHandle || !can_handler.rxQueueHandle || !can_handler.can2RemoteQueueHandle) {
        // can't create handler_queue

        vSemaphoreDelete(can_handler.lock);
        can_handler.lock = NULL;
        return 0;
    }

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)Can_txThread, "can_txThreadhandle", CAN_STK_SIZE_TX, &can_handler,
                              CAN_TASK_PRIO_TX, &can_handler.txThreadHandle) ||
        pdPASS != xTaskCreate((TaskFunction_t)Can_rxThread, "can_rxThreadhandle", CAN_STK_SIZE_RX, &can_handler,
                              CAN_TASK_PRIO_RX, &can_handler.rxThreadHandle)) {
        xSemaphoreGive(can_handler.lock);
        vSemaphoreDelete(can_handler.lock);
        can_handler.lock = NULL;

        vQueueDelete(can_handler.txQueueHandle);
        vQueueDelete(can_handler.rxQueueHandle);
        vQueueDelete(can_handler.can2RemoteQueueHandle);
        return 0;
    }


    /* 5, Init drive                            */

    // 5.1 bsp_can_drive
    bsp_can_driver_init(&bsp_can_driver, bsp_can_driver_send);
    bsp_can_driver.pf_readInit(&hcan1);
    bsp_can_driver.pf_readInit(&hcan2);
    // 5,2 bsp_motor_drice
    bsp_DJIMotor_driver_init(&DJIMotor_driver, bsp_can_handler_motorInit, bsp_can_handler_motorDeinit,
                             bsp_can_handler_DJIMotorDriverSend, append_crc8_check_sum, append_crc16_check_sum,
                             verify_crc16_check_sum);

    can_handler.initFlag = true;
    return 0;
}

/*
************************************************************************************************************************
*/

/**
 *@brief CAN接收中断回调
 *
 * @param hcan
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
    if (hcan == &hcan1) {
        bsp_can_driver.pf_read(&bsp_can_driver, &hcan1);

    }

    else if (hcan == &hcan2) {

        bsp_can_driver.pf_read(&bsp_can_driver, &hcan2);
    }
}

void Check_CAN(can_check_t* canCheck) {
    if (canCheck->InfoUpdateFrame < 1) {
        canCheck->OffLineFlag = 1;
    }

    else {
        canCheck->OffLineFlag = 0;
    }

    canCheck->InfoUpdateFrame = 0;
}
/*
************************************************************************************************************************
*/

/**
 * @brief M3508检测
 *
 */
void Check_M3508(DJIMotors_measure_t* M3508_measure) {

    if (M3508_measure->InfoUpdateFrame < 1) {
        M3508_measure->OffLineFlag = 1; // 离线了
    }

    else {
        M3508_measure->OffLineFlag = 0; // 未离线
    }

    M3508_measure->InfoUpdateFrame = 0;
}


/*
************************************************************************************************************************
*/

/**
 * @brief M6020检测
 *
 */
void Check_M6020(DJIMotors_measure_t* M6020_measure) {

    if (M6020_measure->InfoUpdateFrame < 1) {
        M6020_measure->OffLineFlag = 1; // 离线了
    }

    else {
        M6020_measure->OffLineFlag = 0; // 未离线
    }

    M6020_measure->InfoUpdateFrame = 0;
}

/*
************************************************************************************************************************
*/

/**
 *@brief CAN在线检测
 *
 */
void bsp_can_handler_onlineCheck(void) {
    for (uint8_t i = 0; i < 2; i++) {
        Check_CAN(&can_handler.g_check[i]);
    }

    for (uint8_t i = 0; i < 4; i++) {
        Check_M3508(&can_handler.g_M3508s[i]);
    }

    for (uint8_t i = 0; i < 5; i++) {
        Check_M6020(&can_handler.g_M6020s[i]);
    }
}

/*
************************************************************************************************************************
*/


inline void bspCanHandlerGetMotionCommand(uint8_t* Buffer, bsp_can_handler_t* can_handler) {
	int16_t data[3];
	
	memcpy(data, Buffer, 6);
	
	can_handler->pcCmd.vx = (float)data[0] / 1000;
	can_handler->pcCmd.vy = (float)data[1] / 1000;
	can_handler->pcCmd.wz = (float)data[2] / 1000;
	
}


/*
************************************************************************************************************************
*/

/**
 *@brief CAN处理标志位
 *
 * @param Buffer
 * @param can_handler
 */
inline void bsp_can_handler_getFlagFromGimbal(uint8_t* Buffer, bsp_can_handler_t* can_handler) {
    memcpy(&can_handler->gimbalFlag, Buffer, sizeof(can_handler->gimbalFlag));
}


/*
************************************************************************************************************************
*/

/**
 *@brief CAN处理电源数据
 *
 * @param Buffer
 * @param can_handler
 */
void bsp_can_handler_powerDataUnpack(uint8_t* Buffer, bsp_can_handler_t* can_handler) {

    uint16_t voltage;
    uint16_t current;

    current                           = Buffer[1] << 8 | Buffer[0];
    voltage                           = Buffer[3] << 8 | Buffer[2];

    can_handler->chassisPower.current = (float)current / 100;
    can_handler->chassisPower.voltage = (float)voltage / 100;
    can_handler->chassisPower.power   = can_handler->chassisPower.current * can_handler->chassisPower.voltage;
}
