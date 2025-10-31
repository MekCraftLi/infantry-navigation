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
#include "bsp_can_handler.h"
#include "bsp_dwt.h"
#include "protocol.h"
#include <math.h>



/************************************宏定义*******************************************/
#define CAN_QUEUE_MAX    32

#define CAN_TASK_PRIO_TX osPriorityNormal // 优先级
#define CAN_STK_SIZE_TX  1024             // 任务堆栈大小
#define CAN_TASK_PRIO_RX osPriorityNormal // 优先级
#define CAN_STK_SIZE_RX  1024              // 任务堆栈大小
/***********************************数据声明******************************************/
static bsp_can_driver_t bsp_can_driver;
static bsp_DJIMotor_driver_t DJIMotor_driver;
static bsp_DM4310_driver_t DM4310_driver;
static bsp_CyberGear_driver_t CyberGearDriver; // 小米电机驱动


static uint32_t DWT_CNT_txThread;
static uint32_t DWT_CNT_rxThread;
static uint32_t DWT_CNT_M3508;
static uint32_t DWT_CNT_M2006;

#if GIMBAL == OMNI_GIMBAL_NEO
static uint32_t DWT_CNT_M4310;
#endif /* OMNI_GIMBAL_NEO */

static uint32_t DWT_CNT_ReadRobot;
static uint32_t DWT_CNT_ReadSpeed;
static uint32_t DWT_CNT_M6020;
static uint32_t DWT_CNT_ChassisData;

#if GIMBAL == RUDDER_GIMBAL
static uint32_t DWT_CNT_CyberGear;
#endif
/***********************************函数声明******************************************/



/***********************************全局变量******************************************/
bsp_can_handler_t can_handler = {
    .initFlag       = false,
    .txQueueHandle  = NULL,
    .rxQueueHandle  = NULL,
    .txThreadHandle = NULL,
    .rxThreadHandle = NULL,
};


/***********************************函数定义******************************************/
/*
************************************************************************************************************************
*/
/**
 *@brief CAN2发送M6020电流
 *
 * @param M1_data
 * @param M2_data
 * @param M3_data
 * @param M4_data
 * @return int8_t
 */
int8_t bsp_can_handler_CAN2_setM6020sCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data) {
#if YAW_MODE == VOL_YAW
    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan2
	, CAN_ID_STD, M6020s_TX_ID_HIGH, M1_data, M2_data, M3_data,
                             M4_data);
#elif YAW_MODE == CUR_YAW
	DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan2
	, CAN_ID_STD, M6020s_TX_ID_HIGH_CUR, M1_data, M2_data, M3_data,
                             M4_data);
#endif

    return 0;
}

/*
************************************************************************************************************************
*/
/**
 *@brief CAN1发送电流
 *
 * @param M1_data
 * @param M2_data
 * @param M3_data
 * @param M4_data
 * @return int8_t
 */
int8_t bsp_can_handler_CAN1_setDJIMotorsCurrent(int16_t M1_data, int16_t M2_data, int16_t M3_data, int16_t M4_data) {
#if GIMBAL == OMNI_GIMBAL
    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan1, CAN_ID_STD, DJIMotors_TX_ID_HIGH, M1_data, M2_data, M3_data,
                             M4_data);
#elif GIMBAL == OMNI_GIMBAL_NEO
    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan1, CAN_ID_STD, DJIMotors_TX_ID_LOW, M1_data, M2_data, M3_data,
                             M4_data);
#endif
    return 0;
}
/*
************************************************************************************************************************
*/

/**
 *@brief CAN1发送射击电机电流
 *
 * @param fc1
 * @param fc2
 * @param bc
 * @return int8_t
 */
int8_t bsp_can_handler_CAN1_setDJIMotorShootCurrent(int16_t fc1, int16_t fc2, int16_t bc) {
    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan1, CAN_ID_STD, DJIMotors_TX_ID_LOW, fc1, fc2, 0, 0);
    DJIMotor_driver.pf_write(&DJIMotor_driver, &hcan1, CAN_ID_STD, DJIMotors_TX_ID_HIGH, 0, 0, bc, 0);
    return 0;
}

/*
************************************************************************************************************************
*/

/**
 *@brief CAN2发送遥控器命令
 *
 * @param remoteData
 * @return int8_t
 */
int8_t bsp_can_handler_CAN2_SendRemoteData(uint8_t remoteData[8]) {
    if (can_handler.initFlag == false) {

        // 打印

        return -1;
    }
    if (can_handler.txQueueHandle != NULL) {
        can_TxMess_t can_TxMess;


        can_TxMess.hcan = &hcan2;

        can_TxMess.id_type = CAN_ID_STD;
        can_TxMess.id      = SendRemote_ID;
        memcpy(can_TxMess.Txbuffer, remoteData, 8);

        if (pdPASS != xQueueSend(can_handler.txQueueHandle, (void*)&can_TxMess, (TickType_t)0)) {
        }
    }
    return 0;
}

/*
************************************************************************************************************************
*/

/**
 * @brief CAN2发送标志位
 *
 * @param blockFlag
 * @param shootFireFlag
 * @param pcFlag
 * @param shootMode
 * @param enemyID
 * @return int8_t
 */
int8_t bsp_can_handler_CAN2_SendFlag(uint8_t TurnFlag, uint8_t PC_state, uint8_t current_state, float pitchAngle,
                                     uint8_t identifyFlag, uint8_t pcOffline, uint8_t can1Offline, uint8_t pitchOffline,
                                     uint8_t yawOffline) {
    if (can_handler.initFlag == false) {

        // 打印

        // return NRF_ERROR_INVALID_STATE;
    }

    if (can_handler.txQueueHandle != NULL) {

        can_TxMess_t can_TxMess;
        can_TxMess.hcan    = &hcan2;
        can_TxMess.id_type = CAN_ID_STD;
        can_TxMess.id      = SendFlag_ID;

        GimbalFlagTypeDef gimbalFlag;
        gimbalFlag.turnFlag     = TurnFlag;

        gimbalFlag.pcState      = PC_state;
        gimbalFlag.shootState   = current_state;
        gimbalFlag.pitchAngle   = pitchAngle;
        gimbalFlag.identifyFlag = identifyFlag;
        gimbalFlag.pcOffline    = pcOffline;
        gimbalFlag.can1Offline  = can1Offline;
        gimbalFlag.pitchOffline = pitchOffline;
        gimbalFlag.yawOffline   = yawOffline;


        memcpy(&can_TxMess.Txbuffer, &gimbalFlag, sizeof(gimbalFlag));
        // 摩擦轮开启

        if (pdPASS != xQueueSend(can_handler.txQueueHandle, (void*)&can_TxMess, (TickType_t)0)) {
            //  ret = NRF_ERROR_RESOURCES;
        }
    }

    return 0;
}

/*
************************************************************************************************************************
*/

/*******************任务调度***************************/
static void Can_txThread(void* argument) {
    BaseType_t xResult;
    can_TxMess_t can_TxQueue;

    while (1) {
        // 打印（Cap_txThread working）

        // 挂起多少秒

        // 1.喂狗


        // 2.获取消息队列
        xResult = xQueueReceive(can_handler.txQueueHandle, &can_TxQueue,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {

            // 3.发送消息

            bsp_can_driver.pf_write((void*)can_TxQueue.hcan, can_TxQueue.id_type, can_TxQueue.id, can_TxQueue.Txbuffer,
                                    8);
			
           can_handler.runTime_txThread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        }
    }
}

/*
************************************************************************************************************************
*/

void Can_getRobot(uint8_t rx_data[8]) {
    can_handler.g_referee_rxMessage.heat_limit    = rx_data[0] << 8 | rx_data[1];
    can_handler.g_referee_rxMessage.heat          = rx_data[2] << 8 | rx_data[3];
    can_handler.g_referee_rxMessage.cooling_value = rx_data[4] << 8 | rx_data[5];
	can_handler.g_referee_rxMessage.big_small_FU = (rx_data[6] & 0x02) >> 1;
	can_handler.g_referee_rxMessage.shoot_EnFlag = rx_data[6] & 0X01;
    can_handler.g_referee_rxMessage.color_flag    = rx_data[7];
}

/*
************************************************************************************************************************
*/

void Can_getFireSpeed(uint8_t rx_data[8]) {
	
	memcpy(can_handler.g_referee_rxMessage.fireSpeed.fire_speed_rx, rx_data, sizeof(fire_speed_t)); 
	can_handler.g_referee_rxMessage.shoot_fre = rx_data[4];
	
}


uint8_t dataRX[8];
uint32_t StdId_rx;
static void Can_rxThread(void* argument) {
    BaseType_t xResult;
    Can_rx_Data_t can_rxQueue;

    while (1) {
        // 获取消息队列
        xResult = xQueueReceive(can_handler.rxQueueHandle, &can_rxQueue,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {
        
            uint16_t ID = 0;

            // 对消息进行处理Z

            if (can_rxQueue.Canx == &hcan1) {
#if GIMBAL == RUDDER_GIMBAL
                if ((can_rxQueue.CAN_RxHeader.ExtId & 0xFF) == 0x00) {
                    CyberGearDriver.pf_read(can_rxQueue.CAN_RxHeader.ExtId, can_rxQueue.RxBuffer,
                                            &can_handler.g_CyberGear);

									 can_handler.can_Time.Time_CyberGear = DWT_GetDeltaT((void*)&DWT_CNT_CyberGear);
                }
#endif							
                switch (can_rxQueue.CAN_RxHeader.StdId) {
                    case M3508_ID_1:
                    case M3508_ID_2: {
                        ID = can_rxQueue.CAN_RxHeader.StdId - M3508_ID_1;
                        // 特殊情况，使用2006减速比测试
                        DJIMotor_driver.pf_read(can_rxQueue.RxBuffer,&can_handler.g_M3508s[ID], 1, 0);
										 can_handler.can_Time.Time_M3508 = DWT_GetDeltaT((void*)&DWT_CNT_M3508);
                        break;
                    }
                    case M2006_ID_1: {
                        DJIMotor_driver.pf_read(can_rxQueue.RxBuffer, &can_handler.g_M2006, M2006s_RATIO, 1);
											 can_handler.can_Time.Time_M2006 = DWT_GetDeltaT((void*)&DWT_CNT_M2006);
												break;                   
										} 
#if GIMBAL == OMNI_GIMBAL_NEO
                    case M4310_ID:{
                        DM4310_driver.pf_read(&can_handler.g_DM4310, can_rxQueue.RxBuffer);
											
									 can_handler.can_Time.Time_M4310 = DWT_GetDeltaT((void*)&DWT_CNT_M4310);
                        break;
									}
#endif
                    default: {
                        break;
                    }
                }
     // 帧率统计，数据更新标志位
                can_handler.g_check[0].InfoUpdateFrame++;
                can_handler.g_check[0].InfoUpdateFlag = 1;

            }

            else if (can_rxQueue.Canx == &hcan2) {
                switch (can_rxQueue.CAN_RxHeader.StdId) {
                    case ReadRobot_ID: {
						Can_getRobot(can_rxQueue.RxBuffer);
						 can_handler.can_Time.Time_ReadRobot = DWT_GetDeltaT((void*)&DWT_CNT_ReadRobot);
                        break;
                    }
                    case ReadSpeed_ID: {
                        Can_getFireSpeed(can_rxQueue.RxBuffer);
						can_handler.can_Time.Time_ReadSpeed = DWT_GetDeltaT((void*)&DWT_CNT_ReadSpeed);
                        break;
                    }
                    case M6020_ID_1: {
                        DJIMotor_driver.pf_read(can_rxQueue.RxBuffer, &can_handler.g_M6020, M6020s_RATIO, 1);
												can_handler.can_Time.Time_M6020 = DWT_GetDeltaT((void*)&DWT_CNT_M6020);
                        break;
                    }
                    case ChassisData_ID: {
						
                        memcpy(&can_handler.gChassisData, can_rxQueue.RxBuffer, sizeof(ChassisDataTypeDef));
						
												can_handler.can_Time.Time_ChassisData = DWT_GetDeltaT((void*)&DWT_CNT_ChassisData);
												break;
										}  
                }
                // 帧率统计，数据更新标志位
                can_handler.g_check[1].InfoUpdateFrame++;
                can_handler.g_check[1].InfoUpdateFlag = 1;
        }
				}
       can_handler.rxQueneLen_wait    = uxQueueMessagesWaiting(can_handler.rxQueueHandle);
       can_handler.rxQueneLen_idle   = uxQueueSpacesAvailable(can_handler.rxQueueHandle);

       can_handler.runTime_rxThread = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
    }
}

/*
************************************************************************************************************************
*/


/**
 * @brief CAN初始化
 *
 * @param pData
 * @return int8_t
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
 * @brief CAN大疆电机发送回调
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


/**
 *@brief 扩展帧发送数据
 *
 * @param extID
 * @param pdata
 * @return int8_t
 */
int8_t bspCANHandlerCANTransmit(uint32_t extID, uint8_t* pdata) {
    if (can_handler.initFlag == false) {

        // 打印

        // return NRF_ERROR_INVALID_STATE;
    }

    if (can_handler.txQueueHandle != NULL) {
        can_TxMess_t can_TxMess;
        can_TxMess.hcan    = &hcan1;
        can_TxMess.id_type = CAN_ID_EXT;
        can_TxMess.id      = extID;
        memcpy(&can_TxMess.Txbuffer, pdata, 8);

        if (pdPASS != xQueueSend(can_handler.txQueueHandle, (void*)&can_TxMess, (TickType_t)0)) {

            //  ret = NRF_ERROR_RESOURCES;
        }
    }

    return 0;
}


/*
************************************************************************************************************************
*/

int8_t bsp_can_handler_motorInit() { return 0; }

int8_t bsp_can_handler_motorDeinit() { return 0; }

/*
************************************************************************************************************************
*/
int8_t can_handler_init(void) {
    if (false != can_handler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */

    /* 2,Init  queue                            */
    can_handler.txQueueHandle = xQueueCreate(CAN_QUEUE_MAX, sizeof(can_TxMess_t));
    can_handler.rxQueueHandle = xQueueCreate(CAN_QUEUE_MAX, sizeof(Can_rx_Data_t));

    if (!can_handler.txQueueHandle || !can_handler.rxQueueHandle) {
        // can't create handler_queue

        return 0;
    }

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)Can_txThread, "can_txThreadhandle", CAN_STK_SIZE_TX, NULL,
                              CAN_TASK_PRIO_TX, &can_handler.txThreadHandle) ||
        pdPASS != xTaskCreate((TaskFunction_t)Can_rxThread, "can_rxThreadhandle", CAN_STK_SIZE_RX, NULL,
                              CAN_TASK_PRIO_RX, &can_handler.rxThreadHandle)) {


        vQueueDelete(can_handler.txQueueHandle);
        vQueueDelete(can_handler.rxQueueHandle);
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

    bsp_DM4310_driver_init(&DM4310_driver, &can_handler.g_DM4310);

#if GIMBAL == RUDDER_GIMBAL

    bsp_CyberGear_driver_init(&CyberGearDriver, bsp_can_handler_motorInit, bsp_can_handler_motorDeinit,
                              bspCANHandlerCANTransmit, NULL, NULL, NULL);
#endif
    can_handler.initFlag = true;
    return 0;
}
/*
************************************************************************************************************************
*/

/**
 * @brief CAN消息接收中断回调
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
/*
************************************************************************************************************************
*/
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



/*
************************************************************************************************************************
*/
void Check_DJIMotor(DJIMotors_measure_t* DJIMotor_measure) {

    if (DJIMotor_measure->InfoUpdateFrame < 1) {
        DJIMotor_measure->OffLineFlag = 1; // 离线了
    }

    else {
        DJIMotor_measure->OffLineFlag = 0; // 未离线
    }

    DJIMotor_measure->InfoUpdateFrame = 0;
}
/*
************************************************************************************************************************
*/
void bsp_can_handler_onlineCheck(void) {
    for (uint8_t i = 0; i < 2; i++) {
        Check_CAN(&can_handler.g_check[i]);
    }

    for (uint8_t i = 0; i < 2; i++) {
        Check_DJIMotor(&can_handler.g_M3508s[i]);
    }

    Check_DJIMotor(&can_handler.g_M2006);
    Check_DJIMotor(&can_handler.g_M6020);
}
/*
************************************************************************************************************************
*/

void bsp_can_handler_PosSpdAndTorDM4310(float pos, float spd, float torque) {
    DM4310_driver.pfPosSpdAndCurCtrl(&hcan1, can_handler.g_DM4310.id, pos, spd, torque * 5);
}

/*
************************************************************************************************************************
*/
void bsp_can_handler_enquireDM4310(void) { DM4310_driver.pf_enquire(0x01); }
/*
************************************************************************************************************************
*/

void bsp_can_handler_CAN1_enableDM4310(void) {
    if (can_handler.g_DM4310.para.state == 1) {
        return;
    }
    DM4310_driver.enable(&hcan1, can_handler.g_DM4310.id, MIT_MODE);
}
/*
************************************************************************************************************************
*/
void bsp_can_handler_CAN1_setDM4310Position(float position) {
    can_handler.g_DM4310.ctrl.mode    = pos_mode;
    can_handler.g_DM4310.ctrl.pos_set = -position;
    can_handler.g_DM4310.ctrl.vel_set = 5.0f;
    DM4310_driver.pf_write(&hcan1, &can_handler.g_DM4310);
}
/*
************************************************************************************************************************
*/
void bsp_can_handler_CAN1_disableDM4310(void) {
    if (can_handler.g_DM4310.para.state == 0) {
        return;
    }
    DM4310_driver.pf_disable(&hcan1, can_handler.g_DM4310.id, MIT_MODE);
}
/*
************************************************************************************************************************
*/
void bsp_can_handler_CAN1_setDM4310MIT(float position, float speed, float kp, float kd, float torque) {
    DM4310_driver.pf_MITwrite(&hcan1, &can_handler.g_DM4310, can_handler.g_DM4310.id, position, speed, kp, kd, torque);
}

/*
************************************************************************************************************************
*/
void bsp_can_handler_CAN1_cleanDM4310Err(void) {
    if (can_handler.g_DM4310.para.state != 1 && can_handler.g_DM4310.para.state != 0) {
        DM4310_driver.pf_cleanErr(&hcan1, &can_handler.g_DM4310);
    }
}


/*
************************************************************************************************************************
*/
void bspCANHandlerCAN1EnableCyberGear(void) {
    CyberGearDriver.pf_enable(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
}

/*
************************************************************************************************************************
*/

void bspCANHandlerCAN1DisableCyberGear(void) {
    CyberGearDriver.pf_stop(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
}

/*
************************************************************************************************************************
*/

inline uint8_t bspCANHandlerCAN1GetCyberGearState(void) { return can_handler.g_CyberGear.cyberGearMeasure.mode; }


/*
************************************************************************************************************************
*/

void bspCANHandlerCAN1SetCyberGearTorque(float torque) {

    CyberGearDriver.pf_moveCtrl(&CyberGearDriver, CyberGear_CAN_ID, 0, 0, 0, 0, torque);
}

/*
************************************************************************************************************************
*/

void bspCANHandlerCAN1CyberGearMoveCtrl(float pos, float vel, float kp, float kd, float torque) {
    CyberGearDriver.pf_moveCtrl(&CyberGearDriver, CyberGear_CAN_ID, pos, vel, kp, kd, torque);
}
/*
************************************************************************************************************************
*/

void bspCANHandlerCAN1CyberGearInit(void) {

#if 1
	// 1.使能CyberGear
    CyberGearDriver.pf_enable(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
	// 2.向下运动
	
	can_handler.g_CyberGear.cyberGearMeasure.angle = 100;
    

    float lastPos = can_handler.g_CyberGear.cyberGearMeasure.angle;
	
	while(can_handler.g_CyberGear.cyberGearMeasure.mode != 2) {
		CyberGearDriver.pf_enable(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
		vTaskDelay(100);
	}
	
	CyberGearDriver.pf_moveCtrl(&CyberGearDriver, CyberGear_CAN_ID, 0, 0, 0, 0, -1.5f);

    do {
		lastPos = can_handler.g_CyberGear.cyberGearMeasure.angle;
		vTaskDelay(100);
        CyberGearDriver.pf_enable(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
		vTaskDelay(300);
        
    } while (fabsf(lastPos - can_handler.g_CyberGear.cyberGearMeasure.angle) > 0.1f);
#endif
	
	can_handler.g_CyberGear.cyberGearMeasure.angle = 100.0f;
	
    do {
        CyberGearDriver.pf_setZero(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
        vTaskDelay(10);
    } while (fabsf(can_handler.g_CyberGear.cyberGearMeasure.angle) > 0.3f );

    CyberGearDriver.pf_stop(&CyberGearDriver, CyberGear_CAN_ID, CyberGear_CAN_MASTER_ID);
}


inline uint8_t bspCANHandlerCAN1IsCyberGearOffLine(void) { return can_handler.g_CyberGear.OffLineFlag; }



void bspCanSendMotionCommand (float vx, float vy, float wz) {

	
	int16_t data[3] = {vx * 1000, vy * 1000, wz * 1000};
	
	    if (can_handler.txQueueHandle != NULL) {
        can_TxMess_t can_TxMess;
        can_TxMess.hcan    = &hcan2;
        can_TxMess.id_type = CAN_ID_STD;
        can_TxMess.id      = 0x111;
        memcpy(&can_TxMess.Txbuffer, data, 6);

        if (pdPASS != xQueueSend(can_handler.txQueueHandle, (void*)&can_TxMess, (TickType_t)0)) {

            //  ret = NRF_ERROR_RESOURCES;
        }
    }
}
