/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_ui_handler.c
** @author:             Li JiaHao Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li JiaHao
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/

/************************************头文件*******************************************/
#include "arm_math.h"
#include "bsp_dwt.h"
#include "bsp_ui_handler.h"
#include "protocol.h"
#include "user_lib.h"

/************************************宏定义*******************************************/
#define ui_huart        &huart6

#define UI_TASK_PRIO_TX osPriorityBelowNormal // 优先级
#define UI_STK_SIZE_TX  128                   // 任务堆栈大小

#define ui_maxQueue     16u

// 图形结构体
#define deleteGraph     &ui_handler.g_TXMessage.graphic_dele.Client_Dele

#define singleGraph     &ui_handler.g_TXMessage.graphic_single.Client_graphic_single.grapic_data_struct

#define twoGraph_1      &ui_handler.g_TXMessage.graphic_two.Client_graphic_two.grapic_data_struct[0]
#define twoGraph_2      &ui_handler.g_TXMessage.graphic_two.Client_graphic_two.grapic_data_struct[1]

#define fiveGraph_1     &ui_handler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[0]
#define fiveGraph_2     &ui_handler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[1]
#define fiveGraph_3     &ui_handler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[2]
#define fiveGraph_4     &ui_handler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[3]
#define fiveGraph_5     &ui_handler.g_TXMessage.graphic_five.Client_graphic_five.grapic_data_struct[4]

#define sevenGraph_1    &ui_handler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[0]
#define sevenGraph_2    &ui_handler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[1]
#define sevenGraph_3    &ui_handler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[2]
#define sevenGraph_4    &ui_handler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[3]
#define sevenGraph_5    &ui_handler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[4]
#define sevenGraph_6    &ui_handler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[5]
#define sevenGraph_7    &ui_handler.g_TXMessage.graphic_seven.Client_graphic_seven.grapic_data_struct[6]

#define charGraph       &ui_handler.g_TXMessage.character.Client_character.grapic_data_struct
#define charClient      &ui_handler.g_TXMessage.character.Client_character

#define multiRobot      &ui_handler.g_TXMessage.multiRobot_data

#define cleanScreen(delayTime)                                                                                         \
    do {                                                                                                               \
        uiDriver.pf_deleteAll(deleteGraph);                                                                            \
        uiDriver.pf_Send((void*)&uiDriver, &ui_handler.g_TXMessage, robot_id, UI_DataID_Delete);                       \
        vTaskDelay(delayTime);                                                                                         \
    } while (0);

#define UISend(ID)                                                                                                     \
    do {                                                                                                               \
        uiDriver.pf_Send((void*)&uiDriver, &ui_handler.g_TXMessage, robot_id, ID);                                     \
    } while (0);

#define rad2deg(rad)     (rad * 57.295779513082320876798154814105f)
#define deg2rad(deg)     (deg * 0.01745329251994329576923690768489f)
#define rad2deg_int(rad) ((int32_t)(rad * 57296) / 1000)

#define FORESIGHT_TIME   10


#define GYRO_INDICATOR_1 "001"
#define GYRO_INDICATOR_2 "002"
#define GYRO_INDICATOR_3 "003"
#define FORESIGHT_1      "004"
#define FORESIGHT_2      "005"
/***********************************数据声明******************************************/


static bsp_ui_driver_t uiDriver;
static bsp_usart_driver_t ui_usartDriver;
static uint32_t DWT_CNT_txThread;

uint8_t lastPCFlag;
uint32_t lastTick  = 0;
uint32_t StartTick = 0;
uint16_t testData  = 0;

/***********************************函数声明******************************************/
int8_t bsp_ui_handler_init(void);
void ui_Init(uint8_t robot_id, uint16_t self_ID);
void ui_By_Flag(uint8_t robot_id, uint8_t PC_Flag, uint8_t super_Flag, uint8_t gyro_Flag, uint8_t fire_Flag,
                uint8_t trigger_Flag, uint8_t capEn_Flag, uint8_t capErr_Flag, uint8_t block_Flag, uint8_t contact_Flag,
                uint8_t remote_offline_Flag, uint8_t cap_offline_Flag, uint8_t referee_offline_Flag,
                uint8_t can_offline_Flag, uint8_t motor_offline_Flag, uint16_t heroBullet, uint16_t rudderBullet,
                uint16_t balanceBullet, uint16_t omniBullet);
void ui_By_Frequency(uint16_t robot_id, uint16_t cap_vol, uint8_t gyro_flag, uint8_t diagon_flag, uint8_t contactFlag,
                     uint16_t enemyHP, uint8_t cap_limit_flag, uint8_t cap_err_flag, float relativeAngle,
                     uint16_t selfBullet);
void ShareBulletRemainning(uint16_t bulletRemaining, uint8_t robot_id);
/***********************************全局变量******************************************/

bsp_ui_handler_t ui_handler = {
    .initFlag       = false,
    .pf_init        = bsp_ui_handler_init,
    .pf_drawInit    = ui_Init,
    .pf_ByFlag      = ui_By_Flag,
    .pf_ByFrequency = ui_By_Frequency,
};
/***********************************函数定义******************************************/

/*******************************用户数据定义************************************/

/***********************************接口赋值************************************/

/*******************************************************************************/
int8_t bsp_ui_driver_usartInit(void) { return 0; }

int8_t bsp_ui_driver_usartDeInit(void) { return 0; }

int8_t bsp_ui_driver_callback(uint8_t* pData) { return 0; }


/**
 *@brief 数据发送到队列中
 *
 * @param pData
 * @param size
 * @return int8_t
 */
int8_t bsp_ui_driver_usartWtire(uint8_t* pData, uint16_t size) {
    //  ui_usartDriver.pf_write_DMA(ui_huart,pData,size);
    pData[127] = size;

    if (pdPASS != xQueueSend(ui_handler.txQueueHandle, (void*)pData, (TickType_t)0)) {

        //  ret = NRF_ERROR_RESOURCES;
    }

    return 0;
}


/**
 *@brief 发送线程
 *
 * @param argument
 */
static void ui_txThread(void* argument) {
    BaseType_t xResult        = {0};
    bsp_ui_handler_t* handler = (bsp_ui_handler_t*)argument;
    ui_tx_array_t ui_tx_array;

    while (1) {
        // 打印（Cap_txThread working）

        // 挂起多少秒

        // 1.喂狗

        // 2.获取消息队列

        xResult = xQueueReceive(handler->txQueueHandle, &ui_tx_array,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {
            // 3.发送消息
            uint8_t size = ui_tx_array[127];
            ui_usartDriver.pf_write_DMA(ui_huart, ui_tx_array, size);
            handler->txQueneLen_wait    = uxQueueMessagesWaiting(handler->txQueueHandle);
            handler->txQueneLen_idle   = uxQueueSpacesAvailable(handler->txQueueHandle);
           
            handler->runTime_txThread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        }
    }
}

int8_t bsp_ui_handler_init(void) {
    if (false != ui_handler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */


    /* 2,Init  queue                            */
    ui_handler.txQueueHandle = xQueueCreate(ui_maxQueue, sizeof(ui_tx_array_t));

    if (!ui_handler.txQueueHandle) {
        // can't create handler_queue

        return 0;
    }

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)ui_txThread, "ui_txThreadhandle", UI_STK_SIZE_TX, &ui_handler,
                              UI_TASK_PRIO_TX, &ui_handler.txThreadHandle)) {

        vQueueDelete(ui_handler.txQueueHandle);
        return 0;
    }

    /* 5, Init drive                            */
    bsp_usart_driver_init(&ui_usartDriver, bsp_ui_driver_callback);
    bsp_ui_driver_init(&uiDriver, bsp_ui_driver_usartInit, bsp_ui_driver_usartDeInit, bsp_ui_driver_usartWtire,
                       append_crc8_check_sum, append_crc16_check_sum, verify_crc16_check_sum);

    ui_handler.initFlag = true;
    return 0;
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
    uiDriver.pf_drawEllipse(fiveGraph_1, "x00", UI_Graph_Add, 0, UI_Color_White, 10, 960, 50, 900, 250);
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

void foresightInit(uint8_t robot_id) {

    uint16_t startx1 = 960 + 50 * arm_cos_f32(deg2rad(30)) * 0.8f;
    uint16_t starty1 = 540 + 30 * arm_sin_f32(deg2rad(30)) * 0.8f;
    uint16_t endx1   = 960 + 50 * arm_cos_f32(deg2rad(30)) * 1.5f;
    uint16_t endy1   = 540 + 30 * arm_sin_f32(deg2rad(30)) * 1.5f;
    uint16_t startx2 = 960 + 50 * arm_cos_f32(deg2rad(210)) * 0.8f;
    uint16_t starty2 = 540 + 30 * arm_sin_f32(deg2rad(210)) * 0.8f;
    uint16_t endx2   = 960 + 50 * arm_cos_f32(deg2rad(210)) * 1.5f;
    uint16_t endy2   = 540 + 30 * arm_sin_f32(deg2rad(210)) * 1.5f;

    uiDriver.pf_drawLine(fiveGraph_1, "x01", UI_Graph_Add, 0, UI_Color_Main, 5, startx1, starty1, endx1, endy1);
    uiDriver.pf_drawLine(fiveGraph_2, "x02", UI_Graph_Add, 0, UI_Color_Main, 5, startx2, starty2, endx2, endy2);


    UISend(UI_DataID_Draw5);
    vTaskDelay(50);


    uiDriver.pf_drawArc(twoGraph_1, FORESIGHT_1, UI_Graph_Add, 0, (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink), 59,
                        60, 10, 960, 540, 50, 30);
    uiDriver.pf_drawArc(twoGraph_2, FORESIGHT_2, UI_Graph_Add, 0, (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink), 240,
                        241, 10, 960, 540, 50, 30);
    UISend(UI_DataID_Draw2);
    vTaskDelay(10);
}

void foresightAnimation(uint8_t robot_id, uint8_t* finish) {

    /* 判断该动画是否完成 */
    static uint16_t loadCount = 0;
    if (loadCount >= FORESIGHT_TIME) {
        *finish = 1;
        return;
    } else {
        loadCount++;

        // 角度一从60(420)到260，角度二从240到80
        uint16_t startA1 = (uint16_t)(420 - 160 * (float)loadCount / FORESIGHT_TIME) % 360;
        uint16_t startA2 = (uint16_t)(240 - 160 * (float)loadCount / FORESIGHT_TIME) % 360;


        uiDriver.pf_drawArc(twoGraph_1, FORESIGHT_1, UI_Graph_Change, 0,
                            (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink), startA1, 60, 10, 960, 540, 50, 30);
        uiDriver.pf_drawArc(twoGraph_2, FORESIGHT_2, UI_Graph_Change, 0,
                            (robot_id > 100 ? UI_Color_Cyan : UI_Color_Pink), startA2, 240, 10, 960, 540, 50, 30);
        UISend(UI_DataID_Draw2);
        vTaskDelay(30);
    }
}



/*
************************************************************************************************************************
*/



void ui_Init(uint8_t robot_id, uint16_t selfID) {
    StartTick = xTaskGetTickCount();
    cleanScreen(100);

    vTaskDelay(100);

    GyroIndicatorInit(robot_id);
    vTaskDelay(50);

    foresightInit(robot_id);
}



// 根据标志位更新
void ui_By_Flag(uint8_t robot_id, uint8_t PC_Flag, uint8_t super_Flag, uint8_t gyro_Flag, uint8_t fire_Flag,
                uint8_t trigger_Flag, uint8_t capEn_Flag, uint8_t capErr_Flag, uint8_t block_Flag, uint8_t contact_Flag,
                uint8_t remote_offline_Flag, uint8_t cap_offline_Flag, uint8_t referee_offline_Flag,
                uint8_t can_offline_Flag, uint8_t motor_offline_Flag, uint16_t heroBullet, uint16_t rudderBullet,
                uint16_t balanceBullet, uint16_t omniBullet) {}

// 根据频率更新
void ui_By_Frequency(uint16_t robot_id, uint16_t cap_vol, uint8_t gyro_flag, uint8_t diagon_flag, uint8_t contactFlag,
                     uint16_t enemyHP, uint8_t cap_limit_flag, uint8_t cap_err_flag, float relativeAngle,
                     uint16_t selfBullet) {
    uint32_t tick = xTaskGetTickCount();

    GyroIndicatorUpdate(robot_id, relativeAngle);

    static uint8_t finish;
    if (finish != 1) {
        foresightAnimation(robot_id, &finish);
    }
}
