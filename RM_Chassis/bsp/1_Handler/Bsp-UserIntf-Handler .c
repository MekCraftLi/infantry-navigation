/**
 ***********************************************************************************************************************
 * @file           : Bsp-UserIntf-Handler.c
 * @brief          : UI任务处理线程
 * @author         : Li JiaHao, Li WenHao
 * @date           : 2025-03-07
 ***********************************************************************************************************************
 * @attention
 *
 * UI任务处理线程
 *
 ***********************************************************************************************************************
 **/




/* ------- includes --------------------------------------------------------------------------------------------------*/

#include "Bsp-UserIntf-Handler.h"
#include "arm_math.h"
#include "bsp_dwt.h"
#include "protocol.h"
#include "user_lib.h"




/* ------- typedef ---------------------------------------------------------------------------------------------------*/

typedef ext_client_custom_graphic_seven_t maxGraphMsgTypeDef;




/* ------- define ----------------------------------------------------------------------------------------------------*/

#define UI_TASK_PRIO_TX  osPriorityBelowNormal // 优先级
#define UI_STK_SIZE_TX   256                   // 任务堆栈大小
#define UI_QUEUE_LEN     16u                   // 队列长度

#define UI_USART         &huart6


// 图形结构体
#define deleteGraph      &uiHandler.g_TXMessage.graphic_dele.Client_Dele

#define singleGraph      &uiHandler.g_TXMessage.graphic_single.Client_graphic_single.grapic_data_struct

#define twoGraph_1       &uiHandler.g_TXMessage.graphic_two.Client_graphic_two.grapic_data_struct[0]
#define twoGraph_2       &uiHandler.g_TXMessage.graphic_two.Client_graphic_two.grapic_data_struct[1]

#define fiveGraph_1      &uiHandler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[0]
#define fiveGraph_2      &uiHandler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[1]
#define fiveGraph_3      &uiHandler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[2]
#define fiveGraph_4      &uiHandler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[3]
#define fiveGraph_5      &uiHandler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[4]

#define sevenGraph_1     &uiHandler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[0]
#define sevenGraph_2     &uiHandler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[1]
#define sevenGraph_3     &uiHandler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[2]
#define sevenGraph_4     &uiHandler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[3]
#define sevenGraph_5     &uiHandler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[4]
#define sevenGraph_6     &uiHandler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[5]
#define sevenGraph_7     &uiHandler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[6]

#define charGraph        &uiHandler.g_TXMessage.character.Client_character.grapic_data_struct
#define charClient       &uiHandler.g_TXMessage.character.Client_character

#define multiRobot       &uiHandler.g_TXMessage.multiRobot_data


#define FORESIGHT_TIME   7


#define GYRO_INDICATOR_1 "001"
#define GYRO_INDICATOR_2 "002"
#define GYRO_INDICATOR_3 "003"
#define FORESIGHT_1      "004"
#define FORESIGHT_2      "005"
#define CAP_INDICATOR_1  "006"
#define AV_INDICATOR     "007"
#define LV_INDICATOR     "008"
#define GYRO_INDICATOR   "009"
#define CAP_INDICATOR    "010"

/* ------- macro -----------------------------------------------------------------------------------------------------*/

#define cleanScreen(delayTime)                                                                                         \
    do {                                                                                                               \
        uiDriver.pf_deleteAll(deleteGraph);                                                                            \
        uiDriver.pf_Send((void*)&uiDriver, &uiHandler.g_TXMessage, robot_id, UI_DataID_Delete);                        \
        vTaskDelay(delayTime);                                                                                         \
    } while (0);

#define UISend(ID)                                                                                                     \
    do {                                                                                                               \
        uiDriver.pf_Send((void*)&uiDriver, &uiHandler.g_TXMessage, robot_id, ID);                                      \
    } while (0);

#define rad2deg(rad)     (rad * 57.295779513082320876798154814105f)
#define deg2rad(deg)     (deg * 0.01745329251994329576923690768489f)
#define rad2deg_int(rad) ((int32_t)(rad * 57296) / 1000)



/* ------- function prototypes ---------------------------------------------------------------------------------------*/

int8_t bspUserIntfHandlerInit(void);
void fastDrawThread(void* argument);
void fastSend(uiQueueMsgTypeDef* QueueMsg);
void uiMsgSendThread(void* argument);
void uiMsgSendThread(void* argument);
void uiInit(uint8_t robot_id, uint16_t selfID);
void uiUpdateByFlag(uint8_t robot_id, uint8_t PC_Flag, uint8_t super_Flag, uint8_t gyro_Flag, uint8_t fire_Flag,
                    uint8_t trigger_Flag, uint8_t capEn_Flag, uint8_t capErr_Flag, uint8_t block_Flag,
                    uint8_t contact_Flag, uint8_t remote_offline_Flag, uint8_t cap_offline_Flag,
                    uint8_t referee_offline_Flag, uint8_t can_offline_Flag, uint8_t motor_offline_Flag,
                    uint16_t heroBullet, uint16_t rudderBullet, uint16_t balanceBullet, uint16_t omniBullet);
void uiUpdateByFrequency(uint16_t robot_id, uint16_t cap_vol, uint8_t gyro_flag, uint8_t diagon_flag,
                         uint8_t contactFlag, uint16_t enemyHP, uint8_t cap_limit_flag, uint8_t cap_err_flag,
                         float relativeAngle, uint16_t selfBullet);

static void foresightInit(uint8_t robot_id);
static void foresightAnimation(uint8_t robot_id, uint8_t* finish, uint8_t en);
static void GyroIndicatorUpdate(uint8_t robot_id, float angleRad);
static void GyroIndicatorInit(uint8_t robot_id);
static void campInstructor(uint16_t positionX, uint16_t positionY, uint8_t robot_id, uint8_t delayTime);
static void capIndicatorInit(uint8_t robot_id);
static void capIndicatorUpdate(uint8_t robot_id, float capVol);




/* ------- variables -------------------------------------------------------------------------------------------------*/

BspUIHandlerTypedef uiHandler = {
    .initFlag       = false,
    .pf_init        = bspUserIntfHandlerInit,
    .pf_drawInit    = uiInit,
    .pf_ByFlag      = uiUpdateByFlag,
    .pf_ByFrequency = uiUpdateByFrequency,
};

static BspUSARTDriverTypedef uiUsartDriver;
static BspUIDriverTypedef uiDriver;
static uint32_t dwtCount;




/* ------- function implement ----------------------------------------------------------------------------------------*/

int8_t bspUIDriverUSARTInit(void) { return 0; }
int8_t bspUIDriverUSARTDeInit(void) { return 0; }
int8_t bspUIDriverCallback(uint8_t* pData) { return 0; }

/*
************************************************************************************************************************
*/

/**
 *@brief 将UI图形数据发送到队列中
 *
 * @param QueueMsg
 * @return int8_t
 */
int8_t bspUIDriverUSARTWrite(uint8_t* pData, uint16_t size) {
    pData[127] = size;

    if (pdPASS != xQueueSend(uiHandler.txQueueHandle, pData, (TickType_t)0)) {
        return -1;
    }

    return 0;
}

int8_t bspUIHandlerIntoFastDrawQueue(uiQueueMsgTypeDef* QueueMsg) {
    if (pdPASS != xQueueSend(uiHandler.fastDrawQueueHandle, QueueMsg, (TickType_t)0)) {
        return -1;
    }

    return 0;
}

/*
************************************************************************************************************************
*/

/**
 *@brief UI数据发送线程初始化
 *
 * @return int8_t
 */
int8_t bspUserIntfHandlerInit(void) {
    if (false != uiHandler.initFlag) {
        return 0;
    }


    uiHandler.txQueueHandle       = xQueueCreate(UI_QUEUE_LEN, sizeof(ui_tx_array_t));
    uiHandler.fastDrawQueueHandle = xQueueCreate(UI_QUEUE_LEN, sizeof(ui_tx_array_t));

    if (!uiHandler.txQueueHandle || !uiHandler.fastDrawQueueHandle) {
    
        return 0;
    }

    if (pdPASS != xTaskCreate((TaskFunction_t)uiMsgSendThread, "UIMsgSendThread", UI_STK_SIZE_TX, &uiHandler,
                              UI_TASK_PRIO_TX, &uiHandler.txThreadHandle)) {

        return 0;
    }

    if (pdPASS != xTaskCreate((TaskFunction_t)fastDrawThread, "FastDrawThread", UI_STK_SIZE_TX, &uiHandler,
                              UI_TASK_PRIO_TX, &uiHandler.fastDrawThreadHandle)) {
   
        return 0;
    }

    bsp_usart_driver_init(&uiUsartDriver, bspUIDriverCallback);
    bsp_ui_driver_init(&uiDriver, bspUIDriverUSARTInit, bspUIDriverUSARTDeInit, bspUIDriverUSARTWrite,
                       append_crc8_check_sum, append_crc16_check_sum, verify_crc16_check_sum);

    return 1;
}

/*
************************************************************************************************************************
*/

/**
 * @brief UI数据发送
 *
 * @param argument
 */
void uiMsgSendThread(void* argument) {
    BaseType_t xResult           = {0};
    BspUIHandlerTypedef* handler = (BspUIHandlerTypedef*)argument;
    UITxArrayTypedef uiQueueMsg;


    while (1) {
        xResult = xQueueReceive(handler->txQueueHandle, &uiQueueMsg, portMAX_DELAY);

        if (pdPASS == xResult) {
            uint8_t size = uiQueueMsg[127];
          
            uiUsartDriver.pf_write_DMA(UI_USART, uiQueueMsg, size);
          
            handler->txQueneLen_wait    = uxQueueMessagesWaiting(handler->txQueueHandle);
            handler->txQueneLen_idle   = uxQueueSpacesAvailable(handler->txQueueHandle);
           
            handler->runTime_txThread = DWT_GetDeltaT((void*)&dwtCount);
        }
    }
}

/*
************************************************************************************************************************
*/

/**
 *@brief 快速绘制线程
 *
 * @param argument
 */
static void fastDrawThread(void* argument) {
    BaseType_t xResult           = {0};
    BspUIHandlerTypedef* handler = (BspUIHandlerTypedef*)argument;
    uiQueueMsgTypeDef uiQueueMsg;

    uint8_t index;

    maxGraphMsgTypeDef maxGraphMsg;

    while (1) {
        xResult = xQueueReceive(handler->fastDrawQueueHandle, &uiQueueMsg.graphicData, portMAX_DELAY);

        if (pdPASS == xResult) {

            memcpy(&maxGraphMsg.grapic_data_struct[index++], &uiQueueMsg.graphicData, sizeof(uiQueueMsg));

            if (index == 7) {
                index = 0;
                memcpy(&handler->g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct, &maxGraphMsg,
                       sizeof(maxGraphMsg));
                uint8_t robot_id = uiQueueMsg.robotID;
                UISend(UI_DataID_Draw7);
            }

            handler->fastDrawQueneLen_wait    = uxQueueMessagesWaiting(handler->fastDrawQueueHandle);
            handler->fastDrawQueneLen_idle   = uxQueueSpacesAvailable(handler->fastDrawQueueHandle);
          
            handler->runTime_fastSendThread = DWT_GetDeltaT((void*)&dwtCount);
        }
    }
}

/*
************************************************************************************************************************
*/

/**
 *@brief 快速发送
 *
 * @param QueueMsg
 */
void fastSend(uiQueueMsgTypeDef* QueueMsg) {
    if (pdPASS != xQueueSend(uiHandler.fastDrawQueueHandle, QueueMsg, (TickType_t)0)) {
        return;
    }
}

/*
************************************************************************************************************************
*/

void uiInit(uint8_t robot_id, uint16_t selfID) {
    cleanScreen(100);

    vTaskDelay(100);
    GyroIndicatorInit(robot_id);
    vTaskDelay(50);
    foresightInit(robot_id);
    vTaskDelay(50);
    campInstructor(960, 900, robot_id, 50);
    capIndicatorInit(robot_id);
}

/*
************************************************************************************************************************
*/

/**
 *@brief 根据标志位更新UI
 *
 * @param robot_id
 * @param PC_Flag
 * @param super_Flag
 * @param gyro_Flag
 * @param fire_Flag
 * @param trigger_Flag
 * @param capEn_Flag
 * @param capErr_Flag
 * @param block_Flag
 * @param contact_Flag
 * @param remote_offline_Flag
 * @param cap_offline_Flag
 * @param referee_offline_Flag
 * @param can_offline_Flag
 * @param motor_offline_Flag
 * @param heroBullet
 * @param rudderBullet
 * @param balanceBullet
 * @param omniBullet
 */
void uiUpdateByFlag(uint8_t robot_id, uint8_t PC_Flag, uint8_t super_Flag, uint8_t gyro_Flag, uint8_t fire_Flag,
                    uint8_t trigger_Flag, uint8_t capEn_Flag, uint8_t capErr_Flag, uint8_t block_Flag,
                    uint8_t contact_Flag, uint8_t remote_offline_Flag, uint8_t cap_offline_Flag,
                    uint8_t referee_offline_Flag, uint8_t can_offline_Flag, uint8_t motor_offline_Flag,
                    uint16_t heroBullet, uint16_t rudderBullet, uint16_t balanceBullet, uint16_t omniBullet) {
    static uint8_t lastFireFlag = 0;
    static uint8_t fireUnFinish = 0;
    static uint8_t fireEn;
    if (fire_Flag != 0 && lastFireFlag == 0) {
        fireUnFinish = 1;
        fireEn       = 1;
    } else if (fire_Flag == 0 && lastFireFlag != 0) {
        fireUnFinish = 1;
        fireEn       = 0;
    }
    if (fireUnFinish == 1) {
        foresightAnimation(robot_id, &fireUnFinish, fireEn);
    }

    lastFireFlag = fire_Flag;
    vTaskDelay(10);
}

/*
************************************************************************************************************************
*/

/**
 *@brief 根据频率更新UI
 *
 * @param robot_id
 * @param cap_vol
 * @param gyro_flag
 * @param diagon_flag
 * @param contactFlag
 * @param enemyHP
 * @param cap_limit_flag
 * @param cap_err_flag
 * @param relativeAngle
 * @param selfBullet
 */
void uiUpdateByFrequency(uint16_t robot_id, uint16_t cap_vol, uint8_t gyro_flag, uint8_t diagon_flag,
                         uint8_t contactFlag, uint16_t enemyHP, uint8_t cap_limit_flag, uint8_t cap_err_flag,
                         float relativeAngle, uint16_t selfBullet) {
    uint32_t tick = xTaskGetTickCount();

    GyroIndicatorUpdate(robot_id, relativeAngle);
    vTaskDelay(20);
    capIndicatorUpdate(robot_id, cap_vol);

    vTaskDelay(40);
}

/*
************************************************************************************************************************
*/

/**
 *@brief 小陀螺指示器
 *
 * @param robot_id
 */
void GyroIndicatorInit(uint8_t robot_id) {
    uiDriver.pf_drawArc(fiveGraph_1, "x00", UI_Graph_Add, 0, UI_Color_White, 330, 30, 10, 960, 50, 900, 250);
    float radiusx1 = 900 * 1.1f;
    float radiusy1 = 250 * 1.1f;
    float radiusy2 = 250 * 1.2f;

    uiDriver.pf_drawArc(fiveGraph_2, GYRO_INDICATOR_1, UI_Graph_Add, 0, UI_Color_Cyan, 357, 3, 5, 960, 50, radiusx1,
                        radiusy1);


    uint16_t startx1 = 960 + radiusx1 * arm_sin_f32(deg2rad(357));
    uint16_t starty1 = 50 + radiusy1 * arm_cos_f32(deg2rad(357));
    uint16_t startx2 = 960 + radiusx1 * arm_sin_f32(deg2rad(3));
    uint16_t starty2 = 50 + radiusy1 * arm_cos_f32(deg2rad(3));
    uint16_t endy    = 50 + radiusy2;


    uiDriver.pf_drawLine(fiveGraph_3, GYRO_INDICATOR_2, UI_Graph_Add, 0, UI_Color_Orange, 6, startx1, starty1, 960,
                         endy);
    uiDriver.pf_drawLine(fiveGraph_4, GYRO_INDICATOR_3, UI_Graph_Add, 0, UI_Color_Orange, 6, startx2, starty2, 960,
                         endy);
    UISend(UI_DataID_Draw5);
    vTaskDelay(10);
}
void GyroIndicatorUpdate(uint8_t robot_id, float angleRad) {
    int16_t angleDeg = rad2deg_int(angleRad);
    int16_t startA   = loop_float_constrain(angleDeg - 5, 0, 360);
    int16_t endA     = loop_float_constrain(angleDeg + 5, 0, 360);

    float radiusx1 = 900 * 1.1f;
    float radiusy1 = 250 * 1.1f;
    float radiusx2 = 1080 * 1.15f;
    float radiusy2 = 250 * 1.15f;

    uint16_t startx1 = int16_constrain(960 + radiusx1 * arm_sin_f32(angleRad - deg2rad(3)), 0, 1920);
    uint16_t starty1 = int16_constrain(50 + radiusy1 * arm_cos_f32(angleRad - deg2rad(3)), 0, 1080);
    uint16_t startx2 = int16_constrain(960 + radiusx1 * arm_sin_f32(angleRad + deg2rad(3)), 0, 1920);
    uint16_t starty2 = int16_constrain(50 + radiusy1 * arm_cos_f32(angleRad + deg2rad(3)), 0, 1080);
    uint16_t endx    = int16_constrain(960 + radiusx2 * arm_sin_f32(angleRad), 0, 1920);
    uint16_t endy    = int16_constrain(50 + radiusy2 * arm_cos_f32(angleRad), 0, 1080);

    uiDriver.pf_drawArc(fiveGraph_1, GYRO_INDICATOR_1, UI_Graph_Change, 0, UI_Color_Cyan, startA, endA, 5, 960, 50,
                        radiusx1, radiusy1);
    uiDriver.pf_drawLine(fiveGraph_2, GYRO_INDICATOR_2, UI_Graph_Change, 0, UI_Color_Orange, 6, startx1, starty1, endx,
                         endy);
    uiDriver.pf_drawLine(fiveGraph_3, GYRO_INDICATOR_3, UI_Graph_Change, 0, UI_Color_Orange, 6, startx2, starty2, endx,
                         endy);

    UISend(UI_DataID_Draw5);
    vTaskDelay(10);
}
/*
************************************************************************************************************************
*/

/**
 *@brief 准星
 *
 * @param robot_id
 */
void foresightInit(uint8_t robot_id) {

    uint16_t startx1 = 960 + 50 * arm_cos_f32(deg2rad(30)) * 0.8f;
    uint16_t starty1 = 540 + 30 * arm_sin_f32(deg2rad(30)) * 0.8f;
    uint16_t endx1   = 960 + 50 * arm_cos_f32(deg2rad(30)) * 1.5f;
    uint16_t endy1   = 540 + 30 * arm_sin_f32(deg2rad(30)) * 1.5f;
    uint16_t startx2 = 960 + 50 * arm_cos_f32(deg2rad(210)) * 0.8f;
    uint16_t starty2 = 540 + 30 * arm_sin_f32(deg2rad(210)) * 0.8f;
    uint16_t endx2   = 960 + 50 * arm_cos_f32(deg2rad(210)) * 1.5f;
    uint16_t endy2   = 540 + 30 * arm_sin_f32(deg2rad(210)) * 1.5f;

    float sqrt3 = 1.7320508075688772935274463415059f;

    uiDriver.pf_drawLine(fiveGraph_1, "x08", UI_Graph_Add, 0, UI_Color_Main, 5, startx1, starty1, endx1, endy1);
    uiDriver.pf_drawLine(fiveGraph_2, "x09", UI_Graph_Add, 0, UI_Color_Main, 5, startx2, starty2, endx2, endy2);
    uiDriver.pf_drawLine(fiveGraph_3, "x0a", UI_Graph_Add, 0, UI_Color_Main, 2, 1920 - startx1 + 10 * sqrt3,
                         starty1 - 10, 1920 - endx1, endy1);
    uiDriver.pf_drawLine(fiveGraph_4, "x0b", UI_Graph_Add, 0, UI_Color_Main, 2, 1920 - startx2 - 10 * sqrt3,
                         starty2 + 10, 1920 - endx2, endy2);


    UISend(UI_DataID_Draw5);
    vTaskDelay(50);


    uiDriver.pf_drawArc(twoGraph_1, FORESIGHT_1, UI_Graph_Add, 0, (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink), 59,
                        60, 10, 960, 540, 50, 30);
    uiDriver.pf_drawArc(twoGraph_2, FORESIGHT_2, UI_Graph_Add, 0, (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink), 240,
                        241, 10, 960, 540, 50, 30);
    UISend(UI_DataID_Draw2);
    vTaskDelay(50);

    uiDriver.pf_drawArc(twoGraph_1, "x0c", UI_Graph_Add, 0, UI_Color_Yellow, 300, 60, 3, 960, 540, 50 * 0.8f,
                        30 * 0.8f);
    uiDriver.pf_drawArc(twoGraph_2, "x0d", UI_Graph_Add, 0, UI_Color_Yellow, 120, 240, 3, 960, 540, 50 * 0.8f,
                        30 * 0.8f);
    UISend(UI_DataID_Draw2);
    vTaskDelay(50);

    uiDriver.pf_drawArc(twoGraph_1, GYRO_INDICATOR, UI_Graph_Add, 0, UI_Color_Pink, 200, 250, 3, 960, 540, 50 * 0.9f,
                        30 * 0.9f);
    uiDriver.pf_drawArc(twoGraph_2, CAP_INDICATOR, UI_Graph_Add, 0, UI_Color_Pink, 110, 160, 3, 960, 540, 50 * 0.9f,
                        30 * 0.9f);
    UISend(UI_DataID_Draw2);
    vTaskDelay(50);
}

void foresightAnimation(uint8_t robot_id, uint8_t* finish, uint8_t en) {

    /* 判断该动画是否完成 */
    static uint16_t loadCount = 0;
    if (loadCount >= FORESIGHT_TIME) {
        loadCount = 0;
        *finish   = 0;
        return;
    } else {
        loadCount++;
        uint16_t startA1;
        uint16_t startA2;

        if (en) {

            // 角度一从60(420)到260，角度二从240到80
            startA1 = (uint16_t)(420 - 160 * (float)loadCount / FORESIGHT_TIME) % 360;
            startA2 = (uint16_t)(240 - 160 * (float)loadCount / FORESIGHT_TIME) % 360;
        } else {
            // 角度一从60(420)到260，角度二从240到80
            startA1 = (uint16_t)(250 + 160 * (float)loadCount / FORESIGHT_TIME) % 360;
            startA2 = (uint16_t)(70 + 160 * (float)loadCount / FORESIGHT_TIME) % 360;
        }


        uiDriver.pf_drawArc(twoGraph_1, FORESIGHT_1, UI_Graph_Change, 0,
                            (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink), startA1, 60, 10, 960, 540, 50, 30);
        uiDriver.pf_drawArc(twoGraph_2, FORESIGHT_2, UI_Graph_Change, 0,
                            (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink), startA2, 240, 10, 960, 540, 50, 30);
        UISend(UI_DataID_Draw2);
        vTaskDelay(10);
    }
}

/*
************************************************************************************************************************
*/

/**
 *@brief 阵营指示器
 *
 * @param positionX
 * @param positionY
 * @param robot_id
 * @param delayTime
 */
void campInstructor(uint16_t positionX, uint16_t positionY, uint8_t robot_id, uint8_t delayTime) {
    uiDriver.pf_drawArc(twoGraph_1, "c01", UI_Graph_Add, 0, UI_Color_Main, 130, 210, 3, positionX - 14, positionY + 20,
                        20, 20);
    uiDriver.pf_drawArc(twoGraph_2, "c02", UI_Graph_Add, 0, UI_Color_Main, 155, 225, 3, positionX + 14, positionY + 20,
                        20, 20);

    UISend(UI_DataID_Draw2);
    vTaskDelay(delayTime);

    uiDriver.pf_drawArc(twoGraph_1, "c03", UI_Graph_Add, 0, UI_Color_Main, 298, 315, 3, positionX + 3, positionY - 55,
                        40, 80);
    uiDriver.pf_drawArc(twoGraph_2, "c04", UI_Graph_Add, 0, UI_Color_Main, 43, 62, 3, positionX - 3, positionY - 55, 40,
                        80);

    UISend(UI_DataID_Draw2);
    vTaskDelay(delayTime);

    uiDriver.pf_drawArc(twoGraph_1, "c05", UI_Graph_Add, 0, UI_Color_Main, 15, 180, 3, positionX - 35, positionY - 25,
                        10, 7);
    uiDriver.pf_drawArc(twoGraph_2, "c06", UI_Graph_Add, 0, UI_Color_Main, 180, 345, 3, positionX + 35, positionY - 25,
                        10, 7);

    UISend(UI_DataID_Draw2);
    vTaskDelay(delayTime);

    uiDriver.pf_drawArc(twoGraph_1, "c07", UI_Graph_Add, 0, UI_Color_Main, 230, 270, 3, positionX + 7, positionY - 33,
                        40, 40);
    uiDriver.pf_drawArc(twoGraph_2, "c08", UI_Graph_Add, 0, UI_Color_Main, 90, 130, 3, positionX - 7, positionY - 33,
                        40, 40);

    UISend(UI_DataID_Draw2);
    vTaskDelay(delayTime);

    uiDriver.pf_drawArc(twoGraph_1, "c09", UI_Graph_Add, 0, UI_Color_Main, 217, 230, 3, positionX + 91, positionY + 18,
                        150, 120);
    uiDriver.pf_drawArc(twoGraph_2, "c10", UI_Graph_Add, 0, UI_Color_Main, 130, 143, 3, positionX - 91, positionY + 18,
                        150, 120);

    UISend(UI_DataID_Draw2);
    vTaskDelay(delayTime);

    uiDriver.pf_drawArc(twoGraph_1, "c11", UI_Graph_Add, 0, UI_Color_White, 33, 327, 3, positionX, positionY - 70, 40,
                        15);
    uiDriver.pf_drawArc(twoGraph_2, "c12", UI_Graph_Add, 0, UI_Color_White, 33, 327, 3, positionX, positionY - 76, 50,
                        23);
    UISend(UI_DataID_Draw2);
    vTaskDelay(delayTime);

    uiDriver.pf_drawLine(sevenGraph_1, "c13", UI_Graph_Add, 0, UI_Color_White, 3, positionX - 20, positionY - 25,
                         positionX - 6, positionY - 25);
    uiDriver.pf_drawLine(sevenGraph_2, "c14", UI_Graph_Add, 0, UI_Color_White, 3, positionX - 13, positionY - 25,
                         positionX - 13, positionY - 45);

    uiDriver.pf_drawLine(sevenGraph_3, "c15", UI_Graph_Add, 0, UI_Color_White, 3, positionX, positionY - 23, positionX,
                         positionY - 40);
    uiDriver.pf_drawArc(sevenGraph_4, "c16", UI_Graph_Add, 0, UI_Color_White, 80, 250, 3, positionX - 5, positionY - 40,
                        5, 5);

    uiDriver.pf_drawLine(sevenGraph_5, "c17", UI_Graph_Add, 0, UI_Color_White, 3, positionX + 6, positionY - 23,
                         positionX + 6, positionY - 40);
    uiDriver.pf_drawLine(sevenGraph_6, "c18", UI_Graph_Add, 0, UI_Color_White, 4, positionX + 20, positionY - 23,
                         positionX + 20, positionY - 40);
    uiDriver.pf_drawArc(sevenGraph_7, "c19", UI_Graph_Add, 0, UI_Color_White, 80, 280, 3, positionX + 13,
                        positionY - 40, 7, 5);
    UISend(UI_DataID_Draw7);
    vTaskDelay(delayTime);
}
/*
************************************************************************************************************************
*/

/**
 * @brief 电容指示器
 *
 * @param robot_id
 */
static void capIndicatorInit(uint8_t robot_id) {
    uiDriver.pf_drawArc(fiveGraph_1, "x07", UI_Graph_Add, 0, UI_Color_White, 100, 260, 10, 960, 830, 500, 75);
    uiDriver.pf_drawArc(fiveGraph_2, "x08", UI_Graph_Add, 0, UI_Color_White, 230, 270, 25, 960, 840, 500, 80);
    uiDriver.pf_drawArc(fiveGraph_3, "x09", UI_Graph_Add, 0, UI_Color_White, 90, 130, 25, 960, 840, 500, 80);
    uiDriver.pf_drawArc(fiveGraph_4, CAP_INDICATOR_1, UI_Graph_Add, 0, UI_Color_Purple, 130, 230, 25, 960, 845, 500,
                        75);
    uiDriver.pf_drawArc(fiveGraph_5, "x0a", UI_Graph_Add, 0, UI_Color_White, 150, 210, 3, 960, 860, 500, 75);
    UISend(UI_DataID_Draw5);
    vTaskDelay(50);
}

static void capIndicatorUpdate(uint8_t robot_id, float capVol) {
    int16_t minVol  = 5;
    uint16_t maxVol = 26;
    fp32_constrain(capVol, minVol, maxVol);
    int16_t startA = 130;

    int16_t endA = 130 + 100 * capVol / 21;
    endA         = int16_constrain(endA, startA + 1, 230);
    uint8_t color;
    if (capVol > 18) {
        color = UI_Color_Green;
    } else if (capVol > 12) {
        color = UI_Color_Yellow;
    } else {
        color = UI_Color_Pink;
    }
    uiDriver.pf_drawArc(singleGraph, CAP_INDICATOR_1, UI_Graph_Change, 0, color, startA, endA, 25, 960, 845, 500, 75);

    UISend(UI_DataID_Draw1);
    vTaskDelay(10);
}

/** 精简高帧率UI
 ***********************************************************************************************************************
 ***********************************************************************************************************************
 */



/**
 *@brief 电容指示器初始化
 *
 * @param robot_id
 */
void capInit(uint8_t robot_id) {
    uiDriver.pf_drawArc(fiveGraph_1, "x0e", UI_Graph_Add, 0, UI_Color_White, 100, 260, 10, 960, 830, 500, 75);
    uiDriver.pf_drawArc(fiveGraph_2, "x0f", UI_Graph_Add, 0, UI_Color_White, 230, 270, 25, 960, 840, 500, 80);
    uiDriver.pf_drawArc(fiveGraph_3, "x0g", UI_Graph_Add, 0, UI_Color_White, 90, 130, 25, 960, 840, 500, 80);

    // 动态变化
    uiDriver.pf_drawArc(fiveGraph_4, CAP_INDICATOR_1, UI_Graph_Add, 0, UI_Color_Purple, 130, 230, 25, 960, 845, 500,
                        75);
    uiDriver.pf_drawArc(fiveGraph_5, "x0h", UI_Graph_Add, 0, UI_Color_White, 150, 210, 3, 960, 860, 500, 75);
    UISend(UI_DataID_Draw5);
    vTaskDelay(50);
}


/**
 *@brief 速度指示器初始化
 *
 * @param robot_id
 */
void bottomDividerInit(uint8_t robot_id) {
    uiDriver.pf_drawArc(sevenGraph_1, "x00", UI_Graph_Add, 0, UI_Color_White, 330, 345, 10, 960, 50, 900, 250);
    uiDriver.pf_drawEllipse(sevenGraph_2, "x01", UI_Graph_Add, 0, UI_Color_White, 3, 960, 225, 150, 75);
    uiDriver.pf_drawEllipse(sevenGraph_3, "x02", UI_Graph_Add, 0, UI_Color_White, 6, 960, 218, 165, 85);
    uiDriver.pf_drawArc(sevenGraph_4, "x03", UI_Graph_Add, 0, UI_Color_White, 230, 280, 25, 960, 218, 165 * 1.12,
                        85 * 1.33f);
    uiDriver.pf_drawArc(sevenGraph_5, "x04", UI_Graph_Add, 0, UI_Color_White, 15, 30, 10, 960, 50, 900, 250);
    uiDriver.pf_drawArc(sevenGraph_6, "x05", UI_Graph_Add, 0, UI_Color_White, 80, 130, 25, 960, 218, 165 * 1.12f,
                        85 * 1.33f);

    // 动态变化
    uiDriver.pf_drawCircle(sevenGraph_7, LV_INDICATOR, UI_Graph_Add, 0, UI_Color_Orange, 3, 960, 225, 5);
    UISend(UI_DataID_Draw7);
    vTaskDelay(50);

    // 动态变化
    uiDriver.pf_drawArc(singleGraph, AV_INDICATOR, UI_Graph_Add, 0, UI_Color_Cyan, 280, 80, 10, 960, 225, 150 * 1.2f,
                        75 * 1.2f);
    UISend(UI_DataID_Draw1);
    vTaskDelay(50);

    uiDriver.pf_drawLine(twoGraph_1, "x0i", UI_Graph_Add, 0, UI_Color_Purple, 2, 960 - 75, 225, 960 + 75, 225);
    uiDriver.pf_drawLine(twoGraph_2, "x0j", UI_Graph_Add, 0, UI_Color_Purple, 2, 960, 225 + 37, 960, 225 - 37);
    UISend(UI_DataID_Draw2);
    vTaskDelay(50);
}





/**
 * @brief 角速度显示更新
 *
 * @param robot_id
 * @param angleRad
 * @param graph
 */
void AVGraphConfig(uint8_t robot_id, float speedRad, graphic_data_struct_t* graph) {
    // 量程220度->4r/s
    int16_t speedDeg = rad2deg_int(speedRad);

    // 280 - 80

    uint16_t len   = int16_constrain((speedRad >= 0 ? speedRad : -speedRad) * 160 / 3, 1, 159);
    int16_t startA = (speedRad <= 0 ? 280 : 440 - len) % 360;
    uint16_t endA  = (speedRad <= 0 ? 280 + len : 80) % 360;


    uiDriver.pf_drawArc(graph, AV_INDICATOR, UI_Graph_Change, 0, UI_Color_Cyan, startA, endA, 10, 960, 225, 150 * 1.2f,
                        75 * 1.2f);
}

/**
 *@brief 径向速度显示
 *
 * @param param
 */
void LVGraphConfig(uint8_t robot_id, float LV, float TV, graphic_data_struct_t* graph) {

    LV = fp32_constrain(LV, -5.0f, 5.0f);
    TV = fp32_constrain(TV, -5.0f, 5.0f);

    uint16_t centerX = 960 + TV * 150 / 5;
    uint16_t centerY = 225 + LV * 75 / 5;


    uiDriver.pf_drawCircle(graph, LV_INDICATOR, UI_Graph_Change, 0, UI_Color_Orange, 3, centerX, centerY, 5);
}


/**
 *@brief 电容显示更新
 *
 * @param param
 */

void capGraphConfig(uint8_t robot_id, float capVol, uint8_t err, graphic_data_struct_t* graph) {
    int16_t minVol  = 5;
    uint16_t maxVol = 26;
    fp32_constrain(capVol, minVol, maxVol);
    int16_t startA = 130;
    int16_t endA   = 130 + 100 * capVol / 21;
    endA           = int16_constrain(endA, startA + 1, 230);
    uint8_t color;
    if (capVol > 18) {
        color = UI_Color_Green;
    } else if (capVol > 12) {
        color = UI_Color_Yellow;
    } else {
        color = UI_Color_Pink;
    }

    if (err != 0) {
        color = UI_Color_Black;
    }
    uiDriver.pf_drawArc(graph, CAP_INDICATOR_1, UI_Graph_Change, 0, color, startA, endA, 25, 960, 845, 500, 75);
}

/**
 *@brief 摩擦轮更新
 *
 * @param param
 */
void fircGrpahConfig(uint8_t robot_id, uint8_t* unfinished, uint8_t en, graphic_data_struct_t* graph1,
                     graphic_data_struct_t* graph2) {

    /* 判断该动画是否完成 */
    static uint16_t loadCount = 0;
    if (loadCount >= FORESIGHT_TIME) {
        // 动画完成
        loadCount   = 0;
        *unfinished = 0;
        return;
    } else {
        loadCount++;
        uint16_t startA1;
        uint16_t startA2;

        if (en) {

            // 角度一从60(420)到260，角度二从240到80
            startA1 = (uint16_t)(420 - 160 * (float)loadCount / FORESIGHT_TIME) % 360;
            startA2 = (uint16_t)(240 - 160 * (float)loadCount / FORESIGHT_TIME) % 360;
        } else {
            // 角度一从60(420)到260，角度二从240到80
            startA1 = (uint16_t)(250 + 160 * (float)loadCount / FORESIGHT_TIME) % 360;
            startA2 = (uint16_t)(70 + 160 * (float)loadCount / FORESIGHT_TIME) % 360;
        }


        uiDriver.pf_drawArc(graph1, FORESIGHT_1, UI_Graph_Change, 0, (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink),
                            startA1, 60, 10, 960, 540, 50, 30);
        uiDriver.pf_drawArc(graph2, FORESIGHT_2, UI_Graph_Change, 0, (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink),
                            startA2, 240, 10, 960, 540, 50, 30);
    }
}
void flagFlash(uint8_t robot_id, uint8_t gyroState, uint8_t capState, graphic_data_struct_t* graph1,
               graphic_data_struct_t* graph2) {
    if (gyroState) {
        uiDriver.pf_drawArc(graph1, GYRO_INDICATOR, UI_Graph_Change, 0, UI_Color_Green, 200, 250, 7, 960, 540,
                            50 * 0.9f, 30 * 0.9f);
    } else {
        uiDriver.pf_drawArc(graph1, GYRO_INDICATOR, UI_Graph_Change, 0, UI_Color_Pink, 200, 250, 3, 960, 540, 50 * 0.9f,
                            30 * 0.9f);
    }

    if (capState) {
        uiDriver.pf_drawArc(graph2, CAP_INDICATOR, UI_Graph_Change, 0, UI_Color_Green, 110, 160, 7, 960, 540, 50 * 0.9f,
                            30 * 0.9f);
    } else {
        uiDriver.pf_drawArc(graph2, CAP_INDICATOR, UI_Graph_Change, 0, UI_Color_Pink, 110, 160, 3, 960, 540, 50 * 0.9f,
                            30 * 0.9f);
    }
}



void streamlineUIInit(InitParamTypeDef* param) {

    uint16_t robot_id = param->robot_id;
    vTaskDelay(100);
    // 0.清屏
    cleanScreen(100);
    vTaskDelay(100);

    // 1.电容显示初始化
    capInit(robot_id);

    // 2. 阵容指示器初始化
    campInstructor(960, 900, robot_id, 50);

    // 3. 底部指示器分割线初始化
    bottomDividerInit(robot_id);

    // 4. 准星初始化
    foresightInit(robot_id);


    // 7. 小陀螺指示初始化
    // 8. 摩擦轮指示初始化
    vTaskDelay(50);
}

void streamlineUIflash(UpdateParamTypeDef* param) {
    uint8_t robot_id = param->robot_id;
    uint8_t fireFlag = param->fireFlag;
    static uint8_t lastFireFlag;
    static uint8_t animateUnfinished;
    static uint8_t en;
    // 1.角速度图形结构体显示更新

    AVGraphConfig(robot_id, param->angleRad, sevenGraph_1);

    // 2.径向速度显示

    LVGraphConfig(robot_id, param->LV, param->TV, sevenGraph_2);

    // 3. 电容显示更新

    capGraphConfig(robot_id, param->capVol, param->capErr, sevenGraph_3);

    // 4. 判断开火
    if ((lastFireFlag == 0 && fireFlag != 0)) {
        // 从非开火状态转到开火状态
        animateUnfinished = 1;
        en                = 1;
    } else if (lastFireFlag != 0 && fireFlag == 0) {
        animateUnfinished = 1;
        en                = 0;
    }

    if (animateUnfinished) {
        fircGrpahConfig(robot_id, &animateUnfinished, en, sevenGraph_4, sevenGraph_5);
    }
	
	flagFlash(robot_id, param->gyroState, param->capState, sevenGraph_6, sevenGraph_7);





    lastFireFlag = fireFlag;
    UISend(UI_DataID_Draw7);
}
