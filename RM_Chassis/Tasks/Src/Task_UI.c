#include "1_Handler/bsp_can_handler.h"
#include "1_Handler/bsp_cap_handler.h"
#include "1_Handler/bsp_referee_handler.h"
#include "1_Handler/bsp_remote_handler.h"
#include "1_Handler/bsp_error_handler.h"
#include "init.h"

#if FAST_UI_MODE
#include "1_Handler/Bsp-UserIntf-Handler.h"
#else
#include "1_Handler/bsp_ui_handler.h"
#endif
#include "Task_UI.h"
#include "Task_check.h"
#include "chassis_handler.h"


#include "init.h"

static uint32_t DWT_CNT_txThread;
uint32_t systemTick;
uint32_t currentTick;

uint16_t getEnemyHPById(uint8_t enemyId, uint8_t selfId);


struct {
    uint8_t* robot_id;
    uint8_t* PC_flag;
    uint8_t* cap_super_flag;
    chassis_mode_e* chassis_mode;
    uint8_t gyro_flag;
    uint8_t diagon_flag;
    uint8_t* firc_flag;
    uint8_t* block_flag;
    uint8_t* trigger_flag;
    uint8_t* cap_en_flag;
    uint8_t* cap_err_flag;
    uint32_t* cap_offline_flag;
    uint32_t* motor_offline_flag;
    uint32_t* referee_offline_flag;
    uint32_t* remote_offline_flag;
    uint32_t* can_offline_flag;

    uint8_t* enemyID;

    __packed uint16_t* red_1_HP;
    __packed uint16_t* red_2_HP;
    __packed uint16_t* red_3_HP;
    __packed uint16_t* red_4_HP;
    __packed uint16_t* red_5_HP;
    __packed uint16_t* red_7_HP;
    __packed uint16_t* red_outpost_HP;
    __packed uint16_t* red_base_HP;

    __packed uint16_t* blue_1_HP;
    __packed uint16_t* blue_2_HP;
    __packed uint16_t* blue_3_HP;
    __packed uint16_t* blue_4_HP;
    __packed uint16_t* blue_5_HP;
    __packed uint16_t* blue_7_HP;
    __packed uint16_t* blue_outpost_HP;
    __packed uint16_t* blue_base_HP;

    float* vx;
    float* vy;
    float* wz;
    float* cap_vol;
    float* yawAngle;
    uint16_t* heroBullet;
    uint16_t* uavBullet;
    uint16_t* rudderBullet;
    uint16_t* balanceBullet;
    uint16_t* omniBullet;
    __packed uint16_t* selfBullet;
    uint8_t* contactEnemyFlag;

    uint16_t selfCmdID;

    KeyList_e UI_reflash_key;
    KeyAction_e UI_reflash_keyAction;
    bool (*pf_getKeyMouseAction)(uint8_t KeyMouse, KeyAction_e Action);

    // 堆栈内存历史最小值
    UBaseType_t RAM_Thread;

    // 任务运行的时间
    float runTime_Thread;
} UI_Update =

    {
        .robot_id       = &referee_handler.RXMessage.robot_status.robot_id,
        .PC_flag        = &can_handler.gimbalFlag.PC_flag,
        .cap_super_flag = &cap_handler.cap_txMess.tx_data.superFlag,
        .chassis_mode   = &chassisHandler.chassisData.chassis_mode,
        .firc_flag      = &can_handler.gimbalFlag.firc_flag,
        .trigger_flag   = &can_handler.gimbalFlag.trigger_flag,
        .cap_en_flag    = &chassisHandler.chassisData.chassisFlag.cap_limit_flag,
        .cap_err_flag   = &cap_handler.cap_rxMess.errorFlag,

        .vx       = &chassisHandler.chassisData.realVX,
        .vy       = &chassisHandler.chassisData.realVY,
        .wz       = &chassisHandler.chassisData.realWZ,
        .cap_vol  = &cap_handler.cap_rxMess.voltage,
        .yawAngle = &chassisHandler.chassisData.realRelativeAngle,

        .heroBullet       = &referee_handler.RXMessage.refereeFriendlyForceBulletRemaining.heroBullet,
        .uavBullet        = &referee_handler.RXMessage.refereeFriendlyForceBulletRemaining.uavBullet,
        .rudderBullet     = &referee_handler.RXMessage.refereeFriendlyForceBulletRemaining.rudderBullet,
        .balanceBullet    = &referee_handler.RXMessage.refereeFriendlyForceBulletRemaining.balanceBullet,
        .omniBullet       = &referee_handler.RXMessage.refereeFriendlyForceBulletRemaining.omniBullet,
        .selfBullet       = &referee_handler.RXMessage.projectile_allowance.projectile_allowance_17mm,
        .contactEnemyFlag = &can_handler.gimbalFlag.contactEnemyFlag,
        .block_flag       = &can_handler.gimbalFlag.block_flag,

        .UI_reflash_key       = KEY_Z,
        .UI_reflash_keyAction = KeyAction_CLICK,
        .pf_getKeyMouseAction = GetKeyMouseAction,

//        .cap_offline_flag     = &check_SYSData.cap_offlineFrequency,
//        .motor_offline_flag   = &check_userData.M3508_offlineFrequency,
//        .referee_offline_flag = &check_userData.referee_offlineFrequency,
//        .remote_offline_flag  = &check_userData.remote_offlineFrequency,
//        .can_offline_flag     = &check_userData.can_offlineFrequency,

        .red_1_HP       = &referee_handler.RXMessage.game_robot_HP.red_1_robot_HP,
        .red_2_HP       = &referee_handler.RXMessage.game_robot_HP.red_2_robot_HP,
        .red_3_HP       = &referee_handler.RXMessage.game_robot_HP.red_3_robot_HP,
        .red_4_HP       = &referee_handler.RXMessage.game_robot_HP.red_4_robot_HP,
        .red_5_HP       = &referee_handler.RXMessage.game_robot_HP.red_5_robot_HP,
        .red_7_HP       = &referee_handler.RXMessage.game_robot_HP.red_7_robot_HP,
        .red_outpost_HP = &referee_handler.RXMessage.game_robot_HP.red_outpost_HP,
        .red_base_HP    = &referee_handler.RXMessage.game_robot_HP.red_base_HP,

        .blue_1_HP       = &referee_handler.RXMessage.game_robot_HP.blue_1_robot_HP,
        .blue_2_HP       = &referee_handler.RXMessage.game_robot_HP.blue_2_robot_HP,
        .blue_3_HP       = &referee_handler.RXMessage.game_robot_HP.blue_3_robot_HP,
        .blue_4_HP       = &referee_handler.RXMessage.game_robot_HP.blue_4_robot_HP,
        .blue_5_HP       = &referee_handler.RXMessage.game_robot_HP.blue_5_robot_HP,
        .blue_7_HP       = &referee_handler.RXMessage.game_robot_HP.blue_7_robot_HP,
        .blue_outpost_HP = &referee_handler.RXMessage.game_robot_HP.blue_outpost_HP,
        .blue_base_HP    = &referee_handler.RXMessage.game_robot_HP.blue_base_HP,

        .enemyID = &can_handler.gimbalFlag.contactEnemyFlag,

};

/**

繁杂UI任务

#if FAST_UI_MODE
void uiTask(void const* argument) {

    vTaskDelay(1000);


    uiHandler.pf_drawInit(referee_handler.RXMessage.robot_status.robot_id, 0x203);

    while (1) {
        UI_Update.gyro_flag   = (*UI_Update.chassis_mode == CHASSIS_GYRO);
        UI_Update.diagon_flag = (*UI_Update.chassis_mode == CHASSIS_DIAGON);

        if (UI_Update.pf_getKeyMouseAction(UI_Update.UI_reflash_key, UI_Update.UI_reflash_keyAction)) {
            uiHandler.pf_drawInit(referee_handler.RXMessage.robot_status.robot_id, 0x203);
        }

        systemTick = xTaskGetTickCount();

        uiHandler.pf_ByFlag(*UI_Update.robot_id, *UI_Update.PC_flag, *UI_Update.cap_super_flag, UI_Update.gyro_flag,
                            *UI_Update.firc_flag, *UI_Update.trigger_flag, *UI_Update.cap_en_flag,
                            *UI_Update.cap_err_flag, *UI_Update.block_flag, *UI_Update.contactEnemyFlag,
                            *UI_Update.remote_offline_flag, *UI_Update.cap_offline_flag,
                            *UI_Update.referee_offline_flag, *UI_Update.can_offline_flag, *UI_Update.motor_offline_flag,
                            *UI_Update.heroBullet, *UI_Update.rudderBullet, *UI_Update.balanceBullet,
                            *UI_Update.omniBullet);

        uiHandler.pf_ByFrequency(*UI_Update.robot_id, *UI_Update.cap_vol, UI_Update.gyro_flag, UI_Update.diagon_flag,
                                 *UI_Update.enemyID, getEnemyHPById(*UI_Update.enemyID, *UI_Update.robot_id),
                                 *UI_Update.cap_en_flag, *UI_Update.cap_err_flag, *UI_Update.yawAngle,
                                 *UI_Update.selfBullet);

        UI_Update.RAM_Thread     = uxTaskGetStackHighWaterMark(NULL);
        UI_Update.runTime_Thread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        vTaskDelay(20);
    }
}
#else
void uiTask(void const* argument) {

    vTaskDelay(1000);


    ui_handler.pf_drawInit(referee_handler.RXMessage.robot_status.robot_id, 0x203);

    while (1) {
        UI_Update.gyro_flag   = (*UI_Update.chassis_mode == CHASSIS_GYRO);
        UI_Update.diagon_flag = (*UI_Update.chassis_mode == CHASSIS_DIAGON);

        if (UI_Update.pf_getKeyMouseAction(UI_Update.UI_reflash_key, UI_Update.UI_reflash_keyAction)) {
            ui_handler.pf_drawInit(referee_handler.RXMessage.robot_status.robot_id, 0x203);
        }

        systemTick = xTaskGetTickCount();

        ui_handler.pf_ByFlag(*UI_Update.robot_id, *UI_Update.PC_flag, *UI_Update.cap_super_flag, UI_Update.gyro_flag,
                             *UI_Update.firc_flag, *UI_Update.trigger_flag, *UI_Update.cap_en_flag,
                             *UI_Update.cap_err_flag, *UI_Update.block_flag, *UI_Update.contactEnemyFlag,
                             *UI_Update.remote_offline_flag, *UI_Update.cap_offline_flag,
                             *UI_Update.referee_offline_flag, *UI_Update.can_offline_flag,
                             *UI_Update.motor_offline_flag, *UI_Update.heroBullet, *UI_Update.rudderBullet,
                             *UI_Update.balanceBullet, *UI_Update.omniBullet);

        ui_handler.pf_ByFrequency(*UI_Update.robot_id, *UI_Update.cap_vol, UI_Update.gyro_flag, UI_Update.diagon_flag,
                                  *UI_Update.enemyID, getEnemyHPById(*UI_Update.enemyID, *UI_Update.robot_id),
                                  *UI_Update.cap_en_flag, *UI_Update.cap_err_flag, *UI_Update.yawAngle,
                                  *UI_Update.selfBullet);

        UI_Update.RAM_Thread     = uxTaskGetStackHighWaterMark(NULL);
        UI_Update.runTime_Thread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        vTaskDelay(20);
    }
}
#endif

uint16_t getEnemyHPById(uint8_t enemyId, uint8_t selfId) {
    if (enemyId == 100) {
        return 0;
    }
    if (selfId < 100) {
        switch (enemyId) {
            case 0:
                return *UI_Update.blue_7_HP;
            case 1:
                return *UI_Update.blue_1_HP;
            case 2:
                return *UI_Update.blue_2_HP;
            case 3:
                return *UI_Update.blue_3_HP;
            case 4:
                return *UI_Update.blue_4_HP;
            case 5:
                return *UI_Update.blue_5_HP;
            case 6:
                return *UI_Update.blue_outpost_HP;
        }
    }

    else {
        switch (enemyId) {
            case 0:
                return *UI_Update.red_7_HP;
            case 1:
                return *UI_Update.red_1_HP;
            case 2:
                return *UI_Update.red_2_HP;
            case 3:
                return *UI_Update.red_3_HP;
            case 4:
                return *UI_Update.red_4_HP;
            case 5:
                return *UI_Update.red_5_HP;
            case 6:
                return *UI_Update.red_outpost_HP;
        }
    }
    return 0;
}
*/

/*
********************************************************************************
*/

/**
 * @brief 精简UI显示任务
 *
 * @param argument
 */
InitParamTypeDef initParam;
UpdateParamTypeDef updateParam;
void uiTask(void const* argument) {


    vTaskDelay(1000);
    initParam.robot_id = referee_handler.RXMessage.robot_status.robot_id;
    streamlineUIInit(&initParam);





    while (1) {

        /* 更新参数 */
        initParam.robot_id    = *UI_Update.robot_id;
        updateParam.robot_id  = *UI_Update.robot_id;
        updateParam.angleRad  = *UI_Update.wz;
        updateParam.LV        = *UI_Update.vx;
        updateParam.TV        = *UI_Update.vy;
        updateParam.capVol    = *UI_Update.cap_vol;
        updateParam.fireFlag  = *UI_Update.firc_flag;
        updateParam.capErr    = *UI_Update.cap_err_flag;
        updateParam.gyroState = (*UI_Update.chassis_mode == CHASSIS_GYRO);
        updateParam.capState  = (*UI_Update.cap_en_flag);


        if (UI_Update.pf_getKeyMouseAction(UI_Update.UI_reflash_key, UI_Update.UI_reflash_keyAction)) {
            streamlineUIInit(&initParam);
        }

        streamlineUIflash(&updateParam);
       
        UI_Update.runTime_Thread = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        // 配置角速度显示器
        // 配置径向速度显示
        // 配置横向速度显示
        // 配置电容剩余容量显示
        // 配置摩擦轮状态显示
        vTaskDelay(33);
    }
}
