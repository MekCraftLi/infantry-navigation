/**
 ***********************************************************************************************************************
 * @file           : Bsp-UI-Handler.c
 * @brief          : UI处理与发送线程
 * @author         : 李嘉豪
 * @date           : 2025-5-14
 ***********************************************************************************************************************
 * @attention
 *
 * UI绘制和发送
 *
 ***********************************************************************************************************************
 **/




/* ------- includes --------------------------------------------------------------------------------------------------*/

#include "./bsp_referee_handler.h"
#include "Bsp-UI-Handler.h"
#include "arm_math.h"
#include "bsp_cap_handler.h"
#include "bsp_dwt.h"
#include "chassis_handler.h"
#include "init.h"
#include "power_control.h"
#include "protocol.h"
#include "usart.h"





/* ------- typedef ---------------------------------------------------------------------------------------------------*/


typedef FigureDataTypeDef FigureQueuingItemTypeDef;
typedef uint16_t SendItemTypeDef;




/* ------- define ----------------------------------------------------------------------------------------------------*/

#define UI_QUEUE_MAX_QUQUING 8
#define UI_QUEUE_MAX_SEND    16

#define UI_TASK_PRIO_PLOT    osPriorityNormal
#define UI_TASK_PRIO_SEND    osPriorityNormal
#define UI_TASK_PRIO_POINT   osPriorityNormal

#define UI_STK_SIZE_PLOT     1024
#define UI_STK_SIZE_SEND     256
#define UI_STK_SIZE_POINT    256

#define UI_USART             huart6

#define powerData            power_data

#define POINT_1_X            0.5f
#define POINT_2_X            2.0f
#if CHASSIS == RUDDER_CHASSIS

#define POINT_1_Y 0.266f
#define POINT_2_Y 0.266f
#elif CHASSIS == OMNI_CHASSIS_NEO
#define POINT_1_Y 0.25f
#define POINT_2_Y 0.25f
#endif
/* ------- macro -----------------------------------------------------------------------------------------------------*/

#define DEG_TO_RAD(x) ((x) * 3.14159265358979323846f / 180.0f)
#define RAD_TO_DEG(x) ((x) * 180.0f / 3.14159265358979323846f)




/* ------- function prototypes ---------------------------------------------------------------------------------------*/

void figurePlotThread(void const* argument);
void figureSendThread(void const* argument);
void pointCalculate(void* argument);

void bspUIHandlerFigureQueuing(FigureDataTypeDef*);

static void bspUIHandlerRefereeMsgPack(uint8_t*, uint8_t*, uint16_t, uint16_t);

static int8_t bspUIHandlerUSARTCallback(uint8_t*);

void plotHorizonPoint(float x, float y, float z, float* resultX, float* resultY);


/* ------- variables -------------------------------------------------------------------------------------------------*/

UIHandlerTypeDef uiHandler = {
    .figurePlotThreadInfo.notCreated          = 1,
    .figurePlotThreadInfo.minStackSpaceRemain = 0,
    .figurePlotThreadInfo.processingTime      = 0,
    .figurePlotThreadInfo.taskHandle          = NULL,

    .figureSendThreadInfo.notCreated          = 1,
    .figureSendThreadInfo.minStackSpaceRemain = 0,
    .figureSendThreadInfo.processingTime      = 0,
    .figureSendThreadInfo.taskHandle          = NULL,

    .figureQueuingQueueInfo.queueHandle       = NULL,
    .figureQueuingQueueInfo.queueLen          = 0,
    .figureQueuingQueueInfo.queueUsed         = 0,
    .figureQueuingQueueInfo.queueFree         = 0,

    .sendQueueInfo.queueHandle                = NULL,
    .sendQueueInfo.queueLen                   = 0,
    .sendQueueInfo.queueUsed                  = 0,
    .sendQueueInfo.queueFree                  = 0,

    .lock                                     = NULL,
};

static FigureDriverTypeDef bspFigureDriver;
static bsp_usart_driver_t bspUSARTDriver;

extern PowerData_t power_data;

uint8_t figureGroupState[GROPU_QUANTITY] = {0}; // 图形组状态

static FigureBasicInfoTypeDef basicInfo;

float point1X;
float point1Y;
float point2X;
float point2Y;
float point3X;
float point3Y;
float point4X;
float point4Y;
/* ------- function implement ----------------------------------------------------------------------------------------*/


/**
 *@brief 清屏
 *
 */
static void clearScreen(void) {
    figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_ALL, NULL);
    for (uint8_t i = 0; i < GROPU_QUANTITY; i++) {
        figureGroupState[i] = 0;
    }
}
/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 绘制框架线
 *@note 16个图形
 */
static void plotFrameworkLine(void) {
    static uint8_t* figureState = &figureGroupState[FRAME_WORK_GROUP];


    if (*figureState == 0) {

        basicInfo.figureName[0] = FRAME_WORK_GROUP;
        basicInfo.figureName[1] = 0;
        basicInfo.color         = FIGURE_COLOR_WHITE;
        basicInfo.layer         = 0;
        basicInfo.opsType       = FIGURE_OPS_ADD;
        basicInfo.stOrCtrX      = 650;
        basicInfo.stOrCtrY      = 10;
        basicInfo.width         = 5;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 787, 70);

        basicInfo.figureName[1] = 1;
        basicInfo.stOrCtrX      = 1120 + 50;
        basicInfo.stOrCtrY      = 70 - 50.0f / 2.5f;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 1133, 70);



        basicInfo.figureName[1] = 7;
        basicInfo.stOrCtrX      = 780;
        basicInfo.stOrCtrY      = 158;
        basicInfo.width         = 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 787, 70);

        basicInfo.figureName[1] = 8;
        basicInfo.stOrCtrX      = 1140;
        basicInfo.stOrCtrY      = 158;
        basicInfo.width         = 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 1133, 70);

        basicInfo.figureName[1] = 2;
        basicInfo.stOrCtrX      = 960;
        basicInfo.stOrCtrY      = 60;
        basicInfo.width         = 5;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 600, 100, 300, 342);

        basicInfo.figureName[1] = 3;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 600, 100, 38, 60);



        basicInfo.figureName[1] = 4;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 600, 100, 18, 24);

        basicInfo.figureName[1] = 9;
        basicInfo.stOrCtrY      = 1;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 300, 100, 335, 25);

        basicInfo.figureName[1] = 15;
        basicInfo.stOrCtrY      = 1;
        basicInfo.width         = 12;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 280, 75, 345, 15);

        basicInfo.figureName[1] = 14;
        basicInfo.stOrCtrX      = 930;
        basicInfo.stOrCtrY      = 17;
        basicInfo.width         = 5;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 600, 100, 38, 60);


        basicInfo.figureName[1] = 5;
        basicInfo.stOrCtrX      = 1270;
        basicInfo.stOrCtrY      = 82;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 90, 75, 180, 41);

        basicInfo.figureName[1] = 13;
        basicInfo.stOrCtrY      = 75;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 30, 25, 180, 50);

        basicInfo.figureName[1] = 6;
        basicInfo.stOrCtrX      = 1253;
        basicInfo.stOrCtrY      = 78;
        basicInfo.width         = 2;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 88, 80, 240, 340);

        basicInfo.figureName[1] = 10;
        basicInfo.stOrCtrX      = 960 - 50;
        basicInfo.stOrCtrY      = 50;
        basicInfo.width         = 5;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 960 + 50, 50);

        basicInfo.figureName[1] = 11;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 960 - 80, 10);

        basicInfo.figureName[1] = 12;
        basicInfo.stOrCtrX      = 960 + 50;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 960 + 80, 10);
    }

    *figureState = 0xFF;
}

/*
------------------------------------------------------------------------------------------------------------------------
*/
/**
 *@brief 绘制功能开关
 *
 * @note 22个图形
 */
static void plotGear(void) {
    static uint8_t* figureState        = &figureGroupState[GEAR_GROUP];

    GimbalFlagTypeDef* pGimbalFlag     = &can_handler.gimbalFlag;
    uint8_t shootState                 = pGimbalFlag->shootState;
    functionFlag_t* const functionFlag = &chassisHandler.chassisData.functionFlag;
    const functionFlag_t* pFlag        = &chassisHandler.chassisData.functionFlag;
    static uint8_t lastBulletFlag      = 0xFF;
    static uint8_t lastAccelFlag       = 0xFF;
    static uint8_t lastCapFlag         = 0xFF;

#define BULLET_CENTER_X 850
#define BULLET_CENTER_Y 150

#define ACCEL_CENTER_X  960
#define ACCEL_CENTER_Y  160

#define CAP_CENTER_X    1080
#define CAP_CENTER_Y    150

#define BULLET_SIGN     1
#define ACCEL_SIGN      2
#define CAP_SIGN        3
    basicInfo.figureName[0] = GEAR_GROUP;
    basicInfo.figureName[2] = 0;
    if ((*figureState & 1) == 0) {

        basicInfo.figureName[1] = 0;
        basicInfo.color         = FIGURE_COLOR_WHITE;
        basicInfo.layer         = 0;
        basicInfo.opsType       = FIGURE_OPS_ADD;
        basicInfo.stOrCtrX      = BULLET_CENTER_X;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y;
        basicInfo.width         = 2;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 20, 5, 0, 180);

        basicInfo.figureName[1] = 3;
        basicInfo.stOrCtrX      = BULLET_CENTER_X - 20;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y + 6;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, BULLET_CENTER_X - 20, BULLET_CENTER_Y - 4);

        basicInfo.figureName[1] = 1;
        basicInfo.stOrCtrX      = BULLET_CENTER_X;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y + 6;
        basicInfo.width         = 3;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, BULLET_CENTER_X - 20, BULLET_CENTER_Y + 6);


        basicInfo.figureName[1] = 2;
        basicInfo.stOrCtrX      = BULLET_CENTER_X;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y - 4;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, BULLET_CENTER_X - 20, BULLET_CENTER_Y - 4);

        basicInfo.figureName[1] = 4;
        basicInfo.stOrCtrX      = BULLET_CENTER_X - 35;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y;
        basicInfo.color         = FIGURE_COLOR_CYAN;
        basicInfo.width         = 2;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, BULLET_CENTER_X - 50, BULLET_CENTER_Y);

        basicInfo.figureName[1] = 5;
        basicInfo.stOrCtrX      = BULLET_CENTER_X - 25;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y + 6;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, BULLET_CENTER_X - 40, BULLET_CENTER_Y + 6);

        basicInfo.figureName[1] = 6;
        basicInfo.stOrCtrX      = BULLET_CENTER_X - 25;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y - 6;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, BULLET_CENTER_X - 40, BULLET_CENTER_Y - 6);

        basicInfo.figureName[1] = 7;
        basicInfo.stOrCtrX      = ACCEL_CENTER_X + 2;
        basicInfo.stOrCtrY      = ACCEL_CENTER_Y + 20;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.width         = 8;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, ACCEL_CENTER_X - 15, ACCEL_CENTER_Y);

        basicInfo.figureName[1] = 8;
        basicInfo.stOrCtrX      = ACCEL_CENTER_X - 2;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, ACCEL_CENTER_X + 15, ACCEL_CENTER_Y);

        basicInfo.figureName[1] = 9;
        basicInfo.stOrCtrX      = ACCEL_CENTER_X + 2;
        basicInfo.stOrCtrY      = ACCEL_CENTER_Y + 8;
        basicInfo.color         = FIGURE_COLOR_YELLOW;
        basicInfo.width         = 8;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, ACCEL_CENTER_X - 15, ACCEL_CENTER_Y - 12);

        basicInfo.figureName[1] = 10;
        basicInfo.stOrCtrX      = ACCEL_CENTER_X - 2;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, ACCEL_CENTER_X + 15, ACCEL_CENTER_Y - 12);

        basicInfo.figureName[1] = 11;
        basicInfo.stOrCtrX      = ACCEL_CENTER_X + 2;
        basicInfo.stOrCtrY      = ACCEL_CENTER_Y - 4;
        basicInfo.color         = FIGURE_COLOR_ORANGE;
        basicInfo.width         = 8;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, ACCEL_CENTER_X - 15, ACCEL_CENTER_Y - 24);

        basicInfo.figureName[1] = 12;
        basicInfo.stOrCtrX      = ACCEL_CENTER_X - 2;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, ACCEL_CENTER_X + 15, ACCEL_CENTER_Y - 24);

        // basicInfo.figureName[1] = 13;
        // basicInfo.stOrCtrX      = CAP_CENTER_X;
        // basicInfo.stOrCtrY      = CAP_CENTER_Y - 45;
        // basicInfo.color         = FIGURE_COLOR_CYAN;
        // basicInfo.width         = 5;
        // figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 45, 54, 322, 38);

        // basicInfo.figureName[1] = 14;
        // basicInfo.stOrCtrX      = CAP_CENTER_X;
        // basicInfo.stOrCtrY      = CAP_CENTER_Y + 70;
        // basicInfo.color         = FIGURE_COLOR_WHITE;
        // basicInfo.width         = 2;
        // figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 48, 80, 158, 202);

        // basicInfo.figureName[1] = 15;
        // basicInfo.stOrCtrX      = CAP_CENTER_X;
        // basicInfo.stOrCtrY      = CAP_CENTER_Y;
        // basicInfo.color         = FIGURE_COLOR_WHITE;
        // basicInfo.width         = 6;
        // figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 5, 3, 20, 340);

        basicInfo.figureName[1] = 13;
        basicInfo.stOrCtrX      = CAP_CENTER_X - 5;
        basicInfo.stOrCtrY      = CAP_CENTER_Y + 25;
        basicInfo.color         = FIGURE_COLOR_YELLOW;
        basicInfo.width         = 4;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, CAP_CENTER_X - 10, CAP_CENTER_Y);

        basicInfo.figureName[1] = 14;
        basicInfo.stOrCtrX      = CAP_CENTER_X - 10;
        basicInfo.stOrCtrY      = CAP_CENTER_Y;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, CAP_CENTER_X, CAP_CENTER_Y);

        basicInfo.figureName[1] = 25;
        basicInfo.stOrCtrX      = CAP_CENTER_X;
        basicInfo.stOrCtrY      = CAP_CENTER_Y;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, CAP_CENTER_X - 5, CAP_CENTER_Y - 20);

        basicInfo.figureName[1] = 15;
        basicInfo.stOrCtrX      = CAP_CENTER_X + 5;
        basicInfo.stOrCtrY      = CAP_CENTER_Y + 25;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, CAP_CENTER_X - 5, CAP_CENTER_Y + 25);

        basicInfo.figureName[1] = 22;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, CAP_CENTER_X + 1, CAP_CENTER_Y + 8);

        basicInfo.figureName[1] = 23;
        basicInfo.stOrCtrX      = CAP_CENTER_X + 1;
        basicInfo.stOrCtrY      = CAP_CENTER_Y + 8;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, CAP_CENTER_X + 13, CAP_CENTER_Y + 5);

        basicInfo.figureName[1] = 24;
        basicInfo.stOrCtrX      = CAP_CENTER_X + 13;
        basicInfo.stOrCtrY      = CAP_CENTER_Y + 5;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, CAP_CENTER_X - 5, CAP_CENTER_Y - 20);

        basicInfo.figureName[1] = 16;
        basicInfo.stOrCtrX      = BULLET_CENTER_X;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y - 35;
        basicInfo.color         = FIGURE_COLOR_WHITE;
        basicInfo.width         = 2;
        figureOptIntf.pfPlotEllipse(&bspFigureDriver, &basicInfo, 20, 7);

        basicInfo.figureName[1] = 17;
        basicInfo.stOrCtrX      = ACCEL_CENTER_X;
        basicInfo.stOrCtrY      = ACCEL_CENTER_Y - 40;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 20, 7, 30, 330);


        basicInfo.figureName[1] = 18;
        basicInfo.stOrCtrX      = CAP_CENTER_X;
        basicInfo.stOrCtrY      = CAP_CENTER_Y - 35;
        figureOptIntf.pfPlotEllipse(&bspFigureDriver, &basicInfo, 20, 7);

        *figureState |= 1;
    }

    if (shootState != lastBulletFlag || (*figureState & (1 << BULLET_SIGN)) == 0) {
        basicInfo.figureName[1] = 19;
        basicInfo.stOrCtrX      = BULLET_CENTER_X - 2;
        basicInfo.stOrCtrY      = BULLET_CENTER_Y - 30;
        basicInfo.color         = (shootState > 0) ? FIGURE_COLOR_GREEN : FIGURE_COLOR_PINK;
        basicInfo.width         = 5;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << BULLET_SIGN)) >> BULLET_SIGN) + 1);
        *figureState |= (1 << BULLET_SIGN);
        figureOptIntf.pfPlotEllipse(&bspFigureDriver, &basicInfo, 22, 9);
    }

    if (functionFlag->capFlag.capSuperFlag != lastAccelFlag || ((*figureState & (1 << CAP_SIGN)) >> CAP_SIGN) == 0) {
        basicInfo.figureName[1] = 20;
        basicInfo.stOrCtrX      = ACCEL_CENTER_X;
        basicInfo.stOrCtrY      = ACCEL_CENTER_Y - 35;
        basicInfo.color         = functionFlag->capFlag.capSuperFlag ? FIGURE_COLOR_GREEN : FIGURE_COLOR_PINK;

        basicInfo.width         = 5;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << ACCEL_SIGN)) >> ACCEL_SIGN) + 1);
        *figureState |= (1 << ACCEL_SIGN);
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 22, 9, 45, 315);
    }
    if (pFlag->capFlag.capUseFlag != lastCapFlag || (*figureState & (1 << CAP_SIGN)) == 0) {
        basicInfo.figureName[1] = 21;
        basicInfo.stOrCtrX      = CAP_CENTER_X;
        basicInfo.stOrCtrY      = CAP_CENTER_Y - 30;
        basicInfo.color         = pFlag->capFlag.capUseFlag ? FIGURE_COLOR_GREEN : FIGURE_COLOR_PINK;
        basicInfo.width         = 5;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << CAP_SIGN)) >> CAP_SIGN) + 1);
        *figureState |= (1 << CAP_SIGN);
        figureOptIntf.pfPlotEllipse(&bspFigureDriver, &basicInfo, 22, 9);
    }

    lastBulletFlag = shootState;
    lastAccelFlag  = functionFlag->capFlag.capSuperFlag;
    lastCapFlag    = pFlag->capFlag.capUseFlag;



    *figureState   = 0xFF;
}
/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 绘制电源数据
 *
 * @note 6个图形
 */
static void plotPowerData(void) {
    const float* pChassisPower  = &cap_handler.cap_rxMess.chassisPower;
    const float* pCapPower      = &cap_handler.cap_rxMess.capPower;

    const functionFlag_t* pFlag = &chassisHandler.chassisData.functionFlag;
    const uint16_t* const pPowerLimit =
        &chassisHandler.chassisData.chassis_controlData.controlData.PowerControl.PowerRamp.PowerRamp_set;
    float capPower     = *pCapPower > 0 ? 0 : -*pCapPower;

    // 实际能量上限，应该在最高功率300以下
    int16_t totalPower = int16_constrain(*pChassisPower - *pCapPower, 0, 300);
    // 能画出来的最高功率，160W
    uint16_t powerLimitTemp;

    int16_t totalPowerTemp = int16_constrain(totalPower + capPower, 0, 160);


    static uint16_t lastCapPower;
    static uint16_t lastPowerLimit;
    static uint8_t* figureState = &figureGroupState[POWER_GROUP];
    uint8_t capSwitch           = pFlag->capFlag.capUseFlag;
    static uint8_t lastCapSwitch;
    static int16_t lastTotalPower;


#define LIMIT_LEN           20

#define POWER_STAGE_1       70
#define POWER_STAGE_2       160

#define POWER_LIMIT_LINE    0
#define POWER_VALUE         1
#define CHASSIS_POWER_ARC_1 2
#define CHASSIS_POWER_ARC_2 3
#define CAP_POWER_ARC_1     4
#define CAP_POWER_ARC_2     5


    basicInfo.figureName[0] = POWER_GROUP;
    basicInfo.figureName[1] = POWER_LIMIT_LINE;
    basicInfo.figureName[2] = 0;
    basicInfo.color         = FIGURE_COLOR_PINK;
    basicInfo.layer         = 0;
    basicInfo.opsType       = (FigureOpsEnum)((*figureState & (1 << POWER_LIMIT_LINE) >> POWER_LIMIT_LINE) + 1);
    *figureState |= (1 << POWER_LIMIT_LINE);
    basicInfo.width = 15;



    powerLimitTemp  = int16_constrain(*pPowerLimit, 0, POWER_STAGE_2);



    if (lastPowerLimit != *pPowerLimit) {

        if (powerLimitTemp > POWER_STAGE_1) {
            float theta =
                (powerLimitTemp - POWER_STAGE_1) * DEG_TO_RAD(22) / (POWER_STAGE_2 - POWER_STAGE_1) + DEG_TO_RAD(38);
            basicInfo.stOrCtrX = 960 + 600 * sinf(theta);
            basicInfo.stOrCtrY = 60 + 100 * cosf(theta);
            figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 960 + 550 * sinf(theta), 45 + 64 * cosf(theta));
        } else {
            float theta        = powerLimitTemp * DEG_TO_RAD(221) / POWER_STAGE_1 - DEG_TO_RAD(180);
            basicInfo.stOrCtrX = 1270 + 90 * sinf(theta);
            basicInfo.stOrCtrY = 82 + 75 * cosf(theta);
            figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 1270 + 40 * sinf(theta), 82 + 25 * cosf(theta));
        }
    }

    basicInfo.figureName[1] = POWER_VALUE;
    basicInfo.stOrCtrX      = 1270;
    basicInfo.stOrCtrY      = 90;
    basicInfo.width         = 5;
    basicInfo.color         = FIGURE_COLOR_ORANGE;
    basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << POWER_VALUE)) >> POWER_VALUE) + 1);
    *figureState |= (1 << POWER_VALUE);
    figureOptIntf.pfPrintInt(&bspFigureDriver, &basicInfo, 30, totalPower);

    // 第一段的角度范围 180 + 41  =  121  第一段功率范围: 70
    // 第二段角度范围 60 - 38 = 22 第二段功率范围 160 - 70 = 90
    //    basicInfo.figureName[1] = CHASSIS_POWER_ARC_1;
    //    basicInfo.stOrCtrX      = 1280;
    //    basicInfo.stOrCtrY      = 90;
    //    basicInfo.width         = 30;
    //    basicInfo.color         = FIGURE_COLOR_ORANGE;
    //    basicInfo.opsType       = (FigureOpsEnum)( ((*figureState & (1 << CHASSIS_POWER_ARC_1)) >>
    //    CHASSIS_POWER_ARC_1) + 1); *figureState |= (1 << CHASSIS_POWER_ARC_1); uint16_t chassisPowerTemp      =
    //    int16_constrain(testChassisPower, 0, POWER_STAGE_1); uint16_t chassisPowerTemp2     = testChassisPower -
    //    chassisPowerTemp; uint16_t chassisPowerAngle1    = int16_constrain(chassisPowerTemp * 221 / POWER_STAGE_1, 1,
    //    221); uint16_t chassisPowerEndAngle1 = (chassisPowerAngle1 + 180) % 360;
    //    figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 70, 55, 180, chassisPowerEndAngle1);

    //    if (lastChassisPower >= POWER_STAGE_1 && testChassisPower < POWER_STAGE_1) {
    //        // 如果功率从70以上变为70以下，删除第二段图形
    //        uint8_t chassisPowerArc2Name[3] = {POWER_GROUP, CHASSIS_POWER_ARC_2, 0};
    //        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, chassisPowerArc2Name);
    //        *figureState &= ~(1 << CHASSIS_POWER_ARC_2);
    //    } else if (testChassisPower >= POWER_STAGE_1) {
    //        basicInfo.figureName[1] = CHASSIS_POWER_ARC_2;
    //        basicInfo.stOrCtrX      = 950;
    //        basicInfo.stOrCtrY      = 53;
    //        basicInfo.width         = 30;
    //        basicInfo.color         = FIGURE_COLOR_ORANGE;
    //        basicInfo.opsType       = (FigureOpsEnum)( ((*figureState & (1 << CHASSIS_POWER_ARC_2)) >>
    //        CHASSIS_POWER_ARC_2) + 1); *figureState |= (1 << CHASSIS_POWER_ARC_2); uint16_t chassisPowerAngle2 =
    //        int16_constrain(chassisPowerTemp2 * 22 / (POWER_STAGE_2 - POWER_STAGE_1), 1, 22); uint16_t
    //        chassisPowerEndAngle2 = chassisPowerAngle2 + 38; figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo,
    //        600, 100, 38, chassisPowerEndAngle2);
    //    }

    // 第一段电容功率幅度限制在0到70
    uint16_t capPowerTemp1 = int16_constrain(capPower, 0, POWER_STAGE_1);
    // 第二段限制在70到160 - 70
    uint16_t capPowerTemp2 = int16_constrain(capPower - capPowerTemp1, 0, POWER_STAGE_2 - POWER_STAGE_1);
    uint16_t capPowerAngle1;
    uint16_t capPowerEndAngle1 = 180;
    uint16_t capPowerEndAngle2 = 38;

    if ((capSwitch == 0 && lastCapSwitch == 1) || capPower == 0) {
        // 如果电容开关关闭，清除电容图像
        uint8_t capPowerArc1Name[3] = {POWER_GROUP, CAP_POWER_ARC_1, 0};
        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, capPowerArc1Name);
        *figureState &= ~(1 << CAP_POWER_ARC_1);
        uint8_t capPowerArc2Name[3] = {POWER_GROUP, CAP_POWER_ARC_2, 0};
        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, capPowerArc2Name);
        *figureState &= ~(1 << CAP_POWER_ARC_2);
        capPowerEndAngle1 = 180;
        capPowerEndAngle2 = 38;
    } else if (capSwitch == 1 && capPower > 0) {
        basicInfo.figureName[1] = CAP_POWER_ARC_1;
        basicInfo.stOrCtrX      = 1280;
        basicInfo.stOrCtrY      = 90;
        basicInfo.width         = 30;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << CAP_POWER_ARC_1)) >> CAP_POWER_ARC_1) + 1);
        *figureState |= (1 << CAP_POWER_ARC_1);
        capPowerAngle1    = int16_constrain(capPowerTemp1 * 221 / 70, 1, 221);
        capPowerEndAngle1 = (capPowerAngle1 + 180) % 360;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 70, 55, 180, capPowerEndAngle1);
        if (capPower <= POWER_STAGE_1 && lastCapPower > POWER_STAGE_1) {
            // 如果电容功率从70以上变为70以下，删除第二段图形
            uint8_t capPowerArc2Name[3] = {POWER_GROUP, CAP_POWER_ARC_2, 0};
            figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, capPowerArc2Name);
            *figureState &= ~(1 << CAP_POWER_ARC_2);
            capPowerEndAngle2 = 38;
        } else if (capPower > POWER_STAGE_1) {
            basicInfo.figureName[1] = CAP_POWER_ARC_2;
            basicInfo.stOrCtrX      = 950;
            basicInfo.stOrCtrY      = 53;
            basicInfo.width         = 30;
            basicInfo.color         = FIGURE_COLOR_GREEN;
            basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << CAP_POWER_ARC_2)) >> CAP_POWER_ARC_2) + 1);
            *figureState |= (1 << CAP_POWER_ARC_2);
            uint16_t capPowerAngle2 = int16_constrain(capPowerTemp2 * 22 / 80, 1, 22);
            capPowerEndAngle2       = capPowerAngle2 + 38;
            figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 600, 100, 38, capPowerEndAngle2);
        }
        lastCapPower = capPower;
        // 只有在开始绘制电容功率的时候才会统计
    }


    // chassisPower是裁判系统的释放功率 实际上既包括了底盘移动所需要的功率，也包括了电容充电所需要的功率
    // 所以显示的两段功率一段是电容提供的功率，所以当电容的功率小于零的时候不显示
    // 当电容的释放功率小于零的时候，底盘的功率实际上是底盘的全部功率减去电容的充电功率
    // 当电容的释放功率大于零的时候，底盘的功率就是底盘的全部功率
    if (capSwitch == 0) {
        totalPowerTemp -= capPower;
    }
    uint16_t chassisPowerPure = totalPowerTemp - capPower;

    if (totalPowerTemp < POWER_STAGE_1 && lastTotalPower >= POWER_STAGE_1) {
        uint8_t chassisPowerArc2Name[3] = {POWER_GROUP, CHASSIS_POWER_ARC_2, 0};
        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, chassisPowerArc2Name);
        *figureState &= ~(1 << CHASSIS_POWER_ARC_2);
    }
    if (totalPowerTemp >= POWER_STAGE_1 && lastTotalPower < POWER_STAGE_1) {
        uint8_t chassisPowerArc1Name[3] = {POWER_GROUP, CHASSIS_POWER_ARC_1, 0};
        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, chassisPowerArc1Name);
        *figureState &= ~(1 << CHASSIS_POWER_ARC_1);
    }



    if (totalPowerTemp < POWER_STAGE_1) {
        uint16_t chassisPowerTemp1 = chassisPowerPure;
        basicInfo.figureName[1]    = CHASSIS_POWER_ARC_1;
        basicInfo.stOrCtrX         = 1280;
        basicInfo.stOrCtrY         = 90;
        basicInfo.width            = 30;
        basicInfo.color            = FIGURE_COLOR_ORANGE;
        basicInfo.opsType = (FigureOpsEnum)(((*figureState & (1 << CHASSIS_POWER_ARC_1)) >> CHASSIS_POWER_ARC_1) + 1);
        *figureState |= (1 << CHASSIS_POWER_ARC_1);


        uint16_t chassisPowerAngle1    = int16_constrain(chassisPowerTemp1 * 221 / POWER_STAGE_1, 1, 221);
        uint16_t chassisPowerEndAngle1 = (chassisPowerAngle1 + capPowerEndAngle1) % 360;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 70, 55, capPowerEndAngle1, chassisPowerEndAngle1);
    } else if (capPower < POWER_STAGE_1) {
        // 计算剩余环形条可以存放的功率
        uint16_t chassisPowerTemp1 = (221 - capPowerAngle1) * 70 / 221;
        uint16_t chassisPowerTemp2 = chassisPowerPure - chassisPowerTemp1;
        basicInfo.figureName[1]    = CHASSIS_POWER_ARC_1;
        basicInfo.stOrCtrX         = 1280;
        basicInfo.stOrCtrY         = 90;
        basicInfo.width            = 30;
        basicInfo.color            = FIGURE_COLOR_ORANGE;
        basicInfo.opsType = (FigureOpsEnum)(((*figureState & (1 << CHASSIS_POWER_ARC_1)) >> CHASSIS_POWER_ARC_1) + 1);
        *figureState |= (1 << CHASSIS_POWER_ARC_1);
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 70, 55, capPowerEndAngle1, 41);

        basicInfo.figureName[1] = CHASSIS_POWER_ARC_2;
        basicInfo.stOrCtrX      = 950;
        basicInfo.stOrCtrY      = 53;
        basicInfo.width         = 30;
        basicInfo.color         = FIGURE_COLOR_ORANGE;
        basicInfo.opsType = (FigureOpsEnum)(((*figureState & (1 << CHASSIS_POWER_ARC_2)) >> CHASSIS_POWER_ARC_2) + 1);
        *figureState |= (1 << CHASSIS_POWER_ARC_2);
        uint16_t chassisPowerAngle2 = int16_constrain(chassisPowerTemp2 * 22 / (POWER_STAGE_2 - POWER_STAGE_1), 1, 22);
        uint16_t chassisPowerEndAngle2 = (chassisPowerAngle2 + 38) % 360;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 600, 100, 38, chassisPowerEndAngle2);
    } else if (capPower >= POWER_STAGE_2) {
        uint16_t chassisPowerTemp = chassisPowerPure;
        basicInfo.figureName[1]   = CHASSIS_POWER_ARC_2;
        basicInfo.stOrCtrX        = 950;
        basicInfo.stOrCtrY        = 53;
        basicInfo.width           = 30;
        basicInfo.color           = FIGURE_COLOR_ORANGE;
        basicInfo.opsType = (FigureOpsEnum)(((*figureState & (1 << CHASSIS_POWER_ARC_2)) >> CHASSIS_POWER_ARC_2) + 1);
        *figureState |= (1 << CHASSIS_POWER_ARC_2);
        uint16_t chassisPowerAngle2 = int16_constrain(chassisPowerTemp * 22 / (POWER_STAGE_2 - POWER_STAGE_1), 1, 22);
        uint16_t chassisPowerEndAngle2 = (chassisPowerAngle2 + 38) % 360;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 600, 100, 38, chassisPowerEndAngle2);
    }


    lastPowerLimit = *pPowerLimit;
    lastCapSwitch  = capSwitch;
    lastTotalPower = totalPowerTemp;
}
/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 绘制速度表
 *@note 4个图形
 *
 */
static void plotSpeedometer(void) {
    static uint8_t* figureState = &figureGroupState[SPEEDOMETER_GROUP];

    const float* const pVx      = &chassisHandler.chassisData.chassis_controlData.controlData.realVX;
    const float* const pVy      = &chassisHandler.chassisData.chassis_controlData.controlData.realVY;

    float moveDirection;
    int16_t moveAngle;
    // arm_atan2_f32(*pVy, *pVx, &MoveDirection);

    float moveSpeed = sqrtf(*pVx * *pVx + *pVy * *pVy);

#define MOVE_ANGLE_LINE   0
#define MOVE_SPEED_LINE_1 1
#define MOVE_SPEED_LINE_2 2
#define MOVE_SPEED_LINE_3 3

#define START_POINT_X     (960 - 120)
#define START_POINT_Y     10

#define MID_POINT_X_1     (960 - 60)
#define MID_POINT_Y_1     70

#define MID_POINT_X_2     (960 + 60)
#define MID_POINT_Y_2     70

#define END_POINT_X       (960 + 120)
#define END_POINT_Y       10

#define MAX_SPEED         5

    if (moveSpeed > 0.2f) {
        moveDirection = atan2f(*pVy, *pVx);
        moveAngle     = RAD_TO_DEG(moveDirection);


    } else {
        moveAngle = 0;
    }


    uint16_t startAngle = (moveAngle + 722) % 360;
    uint16_t endAngle   = (moveAngle + 718) % 360;

    if (startAngle > 90 && startAngle < 270) {
        startAngle      = (startAngle + 180) % 360;
        endAngle        = (endAngle + 180) % 360;
        basicInfo.color = FIGURE_COLOR_PINK;
    } else {
        basicInfo.color = FIGURE_COLOR_CYAN;
    }


    basicInfo.figureName[0] = SPEEDOMETER_GROUP;
    basicInfo.figureName[1] = MOVE_ANGLE_LINE;
    basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << MOVE_ANGLE_LINE)) >> MOVE_ANGLE_LINE) + 1);
    *figureState |= (1 << MOVE_ANGLE_LINE);

    basicInfo.layer    = 0;
    basicInfo.stOrCtrX = 960;
    basicInfo.stOrCtrY = 0;
    basicInfo.width    = 14;

    figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 250, 75, endAngle, startAngle);

    uint16_t endX = moveSpeed * (END_POINT_X - START_POINT_X) / MAX_SPEED + START_POINT_X;
    endX          = int16_constrain(endX, START_POINT_X + 1, END_POINT_X - 1);
    static uint16_t lastEndX;
    basicInfo.figureName[0] = SPEEDOMETER_GROUP;
    basicInfo.figureName[2] = 0;

    basicInfo.color         = FIGURE_COLOR_MAIN;

    if (lastEndX >= MID_POINT_X_2 && endX < MID_POINT_X_2) {
        uint8_t moveSpeedLine3Name[3] = {SPEEDOMETER_GROUP, MOVE_SPEED_LINE_3, 0};
        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, moveSpeedLine3Name);
        *figureState &= ~(1 << MOVE_SPEED_LINE_3);
    }
    if (lastEndX >= MID_POINT_X_1 && endX < MID_POINT_X_1) {
        uint8_t moveSpeedLine2Name[3] = {SPEEDOMETER_GROUP, MOVE_SPEED_LINE_2, 0};
        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, moveSpeedLine2Name);
        *figureState &= ~(1 << MOVE_SPEED_LINE_2);
    }
    if (lastEndX < MID_POINT_X_1 && endX >= MID_POINT_X_1) {
        basicInfo.figureName[0] = SPEEDOMETER_GROUP;
        basicInfo.figureName[1] = MOVE_SPEED_LINE_1;
        basicInfo.layer         = 0;
        basicInfo.width         = 30;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << MOVE_SPEED_LINE_1)) >> MOVE_SPEED_LINE_1) + 1);
        *figureState |= (1 << MOVE_SPEED_LINE_1);
        basicInfo.stOrCtrX = START_POINT_X;
        basicInfo.stOrCtrY = START_POINT_Y;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, MID_POINT_X_1, MID_POINT_Y_1);
    }
    if (lastEndX < MID_POINT_X_2 && endX >= MID_POINT_X_2) {
        basicInfo.figureName[0] = SPEEDOMETER_GROUP;
        basicInfo.figureName[1] = MOVE_SPEED_LINE_2;
        basicInfo.width         = 15;
        basicInfo.layer         = 0;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << MOVE_SPEED_LINE_2)) >> MOVE_SPEED_LINE_2) + 1);
        *figureState |= (1 << MOVE_SPEED_LINE_2);
        basicInfo.stOrCtrX = MID_POINT_X_1 - 5;
        basicInfo.stOrCtrY = MID_POINT_Y_1 - 5;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, MID_POINT_X_2 + 5, MID_POINT_Y_2 - 5);
    }

    if (endX < MID_POINT_X_1) {

        basicInfo.figureName[0] = SPEEDOMETER_GROUP;
        basicInfo.figureName[1] = MOVE_SPEED_LINE_1;
        basicInfo.layer         = 0;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << MOVE_ANGLE_LINE)) >> MOVE_ANGLE_LINE) + 1);
        basicInfo.width         = 30;
        *figureState |= (1 << MOVE_ANGLE_LINE);
        basicInfo.stOrCtrX = START_POINT_X;
        basicInfo.stOrCtrY = START_POINT_Y;


        float k1           = (float)(MID_POINT_Y_1 - START_POINT_Y) / (MID_POINT_X_1 - START_POINT_X);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, endX, k1 * (endX - START_POINT_X) + START_POINT_Y);
    } else if (endX >= MID_POINT_X_1 && endX < MID_POINT_X_2) {


        basicInfo.figureName[0] = SPEEDOMETER_GROUP;
        basicInfo.figureName[1] = MOVE_SPEED_LINE_2;
        basicInfo.width         = 15;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << MOVE_SPEED_LINE_2)) >> MOVE_SPEED_LINE_2) + 1);
        *figureState |= (1 << MOVE_SPEED_LINE_2);
        basicInfo.stOrCtrX  = MID_POINT_X_1 - 5;
        basicInfo.stOrCtrY  = MID_POINT_Y_1 - 5;
        uint16_t lengthTemp = endX - MID_POINT_X_1;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, MID_POINT_X_1 + lengthTemp, MID_POINT_Y_1 - 5);


    } else if (endX >= MID_POINT_X_2 && endX < END_POINT_X) {
        basicInfo.figureName[0] = SPEEDOMETER_GROUP;
        basicInfo.figureName[1] = MOVE_SPEED_LINE_3;
        basicInfo.width         = 30;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << MOVE_SPEED_LINE_3)) >> MOVE_SPEED_LINE_3) + 1);
        *figureState |= (1 << MOVE_SPEED_LINE_3);
        basicInfo.stOrCtrX  = MID_POINT_X_2;
        basicInfo.stOrCtrY  = MID_POINT_Y_2;
        uint16_t lengthTemp = endX - MID_POINT_X_2;
        float k2            = (float)(END_POINT_Y - MID_POINT_Y_2) / (END_POINT_X - MID_POINT_X_2);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, MID_POINT_X_2 + lengthTemp,
                                 k2 * (endX - MID_POINT_X_2) + MID_POINT_Y_2);
    }



    lastEndX = endX;
}


/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 绘制电容器电压
 *@note 15个图形
 */
static void plotCapacitanceVoltage(void) {

    uint8_t* figureState        = &figureGroupState[CAPCITITOR_GROUP];
    const functionFlag_t* pFlag = &chassisHandler.chassisData.functionFlag;

    const float* const pVoltage = &cap_handler.cap_rxMess.voltage;
    uint16_t voltageAngle       = int16_constrain(*pVoltage * 30 / 26, 1, 30);

#define VOLTAGE_STAGE_1    7
#define VOLTAGE_STAGE_2    15
#define VOLTAGE_STAGE_3    22
#define VOLTAGE_STAGE_4    26

#define CAP_VOLTAGE_LINE_1 1
#define CAP_VOLTAGE_LINE_2 2
#define CAP_VOLTAGE_VALUE  3

    if ((*figureState & 0x01) == 0) {
        basicInfo.figureName[0] = CAPCITITOR_GROUP;
        basicInfo.figureName[1] = 0;
        basicInfo.figureName[2] = 0;
        basicInfo.color         = FIGURE_COLOR_CYAN;
        basicInfo.layer         = 0;
        basicInfo.width         = 5;
        basicInfo.opsType       = FIGURE_OPS_ADD;
        basicInfo.stOrCtrX      = 860;
        basicInfo.stOrCtrY      = 800;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 840, 780);

        basicInfo.figureName[2] = 1;
        basicInfo.stOrCtrX      = 840;
        basicInfo.stOrCtrY      = 780;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 860, 760);

        basicInfo.figureName[2] = 2;
        basicInfo.stOrCtrX      = 860;
        basicInfo.stOrCtrY      = 800;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 875, 800);

        basicInfo.figureName[2] = 3;
        basicInfo.stOrCtrX      = 860;
        basicInfo.stOrCtrY      = 760;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 875, 760);

        basicInfo.figureName[2] = 4;
        basicInfo.stOrCtrX      = 1060;
        basicInfo.stOrCtrY      = 800;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 1080, 780);
        basicInfo.figureName[2] = 5;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 1045, 800);

        basicInfo.figureName[2] = 6;
        basicInfo.stOrCtrY      = 760;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 1080, 780);
        basicInfo.figureName[2] = 7;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 1045, 760);

        basicInfo.figureName[2] = 8;
        basicInfo.stOrCtrY      = 780;
        basicInfo.stOrCtrX      = 865;
        basicInfo.width         = 25;
        basicInfo.color         = FIGURE_COLOR_WHITE;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 885, 780);

        basicInfo.figureName[2] = 9;
        basicInfo.stOrCtrX      = 1055;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 1035, 780);

        basicInfo.figureName[2] = 10;
        basicInfo.stOrCtrX      = 960;
        basicInfo.stOrCtrY      = 1000;
        basicInfo.width         = 5;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 800, 220, 190, 220);


        basicInfo.figureName[2] = 11;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 800, 220, 140, 170);

        *figureState |= 1;
    }
    basicInfo.figureName[2] = 0;

    basicInfo.figureName[0] = CAPCITITOR_GROUP;
    basicInfo.figureName[1] = CAP_VOLTAGE_LINE_1;
    basicInfo.stOrCtrX      = 960;
    basicInfo.stOrCtrY      = 980;
    basicInfo.width         = 15;

    if (pFlag->capFlag.capUseFlag == 0) {
        basicInfo.color = FIGURE_COLOR_CYAN;
    } else if (*pVoltage > VOLTAGE_STAGE_3) {
        basicInfo.color = FIGURE_COLOR_GREEN;
    } else if (*pVoltage > VOLTAGE_STAGE_2) {
        basicInfo.color = FIGURE_COLOR_ORANGE;
    } else if (*pVoltage > VOLTAGE_STAGE_1) {
        basicInfo.color = FIGURE_COLOR_PINK;
    } else {
        basicInfo.color = FIGURE_COLOR_BLACK;
    }

    basicInfo.opsType = (FigureOpsEnum)(((*figureState & (1 << CAP_VOLTAGE_LINE_1)) >> CAP_VOLTAGE_LINE_1) + 1);
    *figureState |= (1 << CAP_VOLTAGE_LINE_1);
    figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 800, 220, 190, 190 + voltageAngle);

    basicInfo.figureName[1] = CAP_VOLTAGE_LINE_2;
    basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << CAP_VOLTAGE_LINE_2)) >> CAP_VOLTAGE_LINE_2) + 1);
    *figureState |= (1 << CAP_VOLTAGE_LINE_2);
    figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 800, 220, 170 - voltageAngle, 170);

    basicInfo.figureName[1] = CAP_VOLTAGE_VALUE;
    basicInfo.stOrCtrX      = 915;
    basicInfo.stOrCtrY      = 790;
    basicInfo.width         = 2;
    basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << CAP_VOLTAGE_VALUE)) >> CAP_VOLTAGE_VALUE) + 1);
    *figureState |= (1 << CAP_VOLTAGE_VALUE);
    figureOptIntf.pfPrintFloat(&bspFigureDriver, &basicInfo, 20, *pVoltage);
}

/*
------------------------------------------------------------------------------------------------------------------------
*/
/**
 * @brief 绘制陀螺速度
 * @note 6个图形
 */
static void plotGyroSpeed(void) {
    static uint8_t* figureState = &figureGroupState[GYRO_SPEED_GROUP];
    const float* pGyroSpeed     = &chassisHandler.chassisData.chassis_controlData.controlData.realWZ;

#define GYRO_SPEED_LINE_1 1
#define GYRO_SPEED_VALUE  2

    basicInfo.figureName[0] = GYRO_SPEED_GROUP;

    if ((*figureState & 1) == 0) {

        basicInfo.figureName[1] = 0;
        basicInfo.figureName[2] = 0;
        basicInfo.color         = FIGURE_COLOR_WHITE;
        basicInfo.opsType       = FIGURE_OPS_ADD;
        basicInfo.layer         = 0;
        basicInfo.width         = 10;
        basicInfo.stOrCtrX      = 850;
        basicInfo.stOrCtrY      = 250;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 875, 250);

        basicInfo.figureName[2] = 1;
        basicInfo.stOrCtrY      = 200;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 875, 200);

        basicInfo.figureName[2] = 2;
        basicInfo.stOrCtrX      = 595;
        basicInfo.stOrCtrY      = 185;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 570, 182);


        basicInfo.figureName[2] = 3;
        basicInfo.stOrCtrX      = 590;
        basicInfo.stOrCtrY      = 235;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 565, 232);



        *figureState |= 1;
    }



    basicInfo.figureName[1] = GYRO_SPEED_LINE_1;
    basicInfo.figureName[2] = 0;
    basicInfo.color         = FIGURE_COLOR_GREEN;
    basicInfo.layer         = 0;
    basicInfo.width         = 25;
    basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << GYRO_SPEED_LINE_1)) >> GYRO_SPEED_LINE_1) + 1);
    *figureState |= (1 << GYRO_SPEED_LINE_1);
    basicInfo.stOrCtrX = 850;
    basicInfo.stOrCtrY = 195;
    int16_t gyroAngle  = int16_constrain(20 * *pGyroSpeed, 1, 60);
    figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 300, 30, 360 - gyroAngle, 360);

    basicInfo.figureName[1] = GYRO_SPEED_VALUE;
    basicInfo.figureName[2] = 0;
    basicInfo.color         = FIGURE_COLOR_WHITE;
    basicInfo.stOrCtrX      = 890;
    basicInfo.stOrCtrY      = 235;
    basicInfo.width         = 2;
    basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << GYRO_SPEED_VALUE)) >> GYRO_SPEED_VALUE) + 1);
    *figureState |= (1 << GYRO_SPEED_VALUE);
    figureOptIntf.pfPrintFloat(&bspFigureDriver, &basicInfo, 20, fabsf(*pGyroSpeed));
}
/*
------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 绘制地平线
 * @note 2个图形
 *
 */
void plotHorizonLine(void) {
    static uint8_t* figureState = &figureGroupState[HORIZON_GROUP];
 //   const float* yawAngle       = &can_handler.g_M6020s[4].realAngle;
	const float* yawAngle = &chassisHandler.chassisData.chassis_controlData.control_motorData.YawRealAngle;

    static float lastYawAngle;

#define HORIZON_LINE_1 0
#define HORIZON_LINE_2 1

    if (*yawAngle < -0.4f ||
        *yawAngle > 0.540728271f && (lastYawAngle < 0.540728271f && lastYawAngle > -0.4f)) {
        uint8_t LINE1[3] = {HORIZON_GROUP, HORIZON_LINE_1, 0};
        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, LINE1);
        LINE1[1] = HORIZON_LINE_2;
        figureOptIntf.pfDelFigure(&bspFigureDriver, FIGURE_DEL_NAME, LINE1);
        *figureState = 0;
    } else if (*yawAngle > -0.4f || *yawAngle < 0.540728271f) {

        basicInfo.figureName[0] = HORIZON_GROUP;
        basicInfo.figureName[1] = HORIZON_LINE_1;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = point1X;
        basicInfo.stOrCtrY      = point1Y;
        basicInfo.width         = 5;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << HORIZON_LINE_1)) >> HORIZON_LINE_1) + 1);
        *figureState |= (1 << HORIZON_LINE_1);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, point2X, point2Y);

        basicInfo.figureName[1] = HORIZON_LINE_2;
        basicInfo.stOrCtrX      = point3X;
        basicInfo.stOrCtrY      = point3Y;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << HORIZON_LINE_2)) >> HORIZON_LINE_2) + 1);
        *figureState |= (1 << HORIZON_LINE_2);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, point4X, point4Y);

    lastYawAngle = *yawAngle;
	}

}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 绘制离线警告
 *@note 16个图形
 */
void offlineWorning(void) {
    static uint8_t* figureState   = &figureGroupState[OFFLINE_GROUP];

    const uint8_t* pMotorOffline1 = &can_handler.g_M3508s[0].OffLineFlag;
    const uint8_t* pMotorOffline2 = &can_handler.g_M3508s[1].OffLineFlag;
    const uint8_t* pMotorOffline3 = &can_handler.g_M3508s[2].OffLineFlag;
    const uint8_t* pMotorOffline4 = &can_handler.g_M3508s[3].OffLineFlag;

    const uint8_t* pMotorOffline5 = &can_handler.g_M6020s[0].OffLineFlag;
    const uint8_t* pMotorOffline6 = &can_handler.g_M6020s[1].OffLineFlag;
    const uint8_t* pMotorOffline7 = &can_handler.g_M6020s[2].OffLineFlag;
    const uint8_t* pMotorOffline8 = &can_handler.g_M6020s[3].OffLineFlag;
    const uint8_t* pMotorOffline9 = &can_handler.g_M6020s[4].OffLineFlag;

    const uint8_t* pRemoteOffline = &remote_handler.remote_check.OffLineFlag;

    uint8_t driverOffline         = 0;
    uint8_t rudderOffline         = 0;
    static uint8_t lastDriverOffline;
    static uint8_t lastRudderOffline;
    static uint8_t lastRemoteOffline;


    if (*pMotorOffline1 || *pMotorOffline2 || *pMotorOffline3 || *pMotorOffline4) {
        driverOffline = 1;
    }

    if (*pMotorOffline5 || *pMotorOffline6 || *pMotorOffline7 || *pMotorOffline8 || *pMotorOffline9) {
        rudderOffline = 1;
    }



    basicInfo.figureName[0] = OFFLINE_GROUP;
    basicInfo.figureName[2] = 0;
#define DRIVER_OFFLINE 1
#define RUDDER_OFFLINE 2
#define REMOTE_OFFLINE 3
    if ((*figureState & 0x01) == 0) {
        basicInfo.figureName[1] = 0;
        basicInfo.stOrCtrX      = 700;
        basicInfo.stOrCtrY      = 80;
        basicInfo.width         = 3;
        basicInfo.color         = FIGURE_COLOR_MAIN;
        basicInfo.opsType       = FIGURE_OPS_ADD;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 750, 95);

        basicInfo.figureName[2] = 1;
        basicInfo.stOrCtrY      = 110;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 750, 120);

        basicInfo.figureName[2] = 2;
        basicInfo.width         = 7;
        basicInfo.stOrCtrX      = 700;
        basicInfo.stOrCtrY      = 80;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 700, 110);

        basicInfo.figureName[2] = 3;
        basicInfo.stOrCtrX      = 750;
        basicInfo.stOrCtrY      = 95;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 750, 120);

        basicInfo.figureName[2] = 4;
        basicInfo.stOrCtrX      = 710;
        basicInfo.stOrCtrY      = 90;
        basicInfo.width         = 1;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 740, 98);

        basicInfo.figureName[2] = 5;

        basicInfo.stOrCtrY      = 96;

        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 740, 104);

        basicInfo.figureName[2] = 6;
        basicInfo.stOrCtrX      = 710;
        basicInfo.stOrCtrY      = 103;
        basicInfo.width         = 1;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 740, 110);

        basicInfo.figureName[2] = 7;
        basicInfo.stOrCtrX      = 700;
        basicInfo.stOrCtrY      = 95;
        basicInfo.width         = 7;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 690, 93);


        basicInfo.figureName[2] = 8;
        basicInfo.stOrCtrX      = 620;
        basicInfo.stOrCtrY      = 75;
        basicInfo.width         = 5;
        figureOptIntf.pfPlotEllipse(&bspFigureDriver, &basicInfo, 3, 5);

        basicInfo.figureName[2] = 9;
        basicInfo.width         = 6;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 13, 15, 45 - 10, 135 - 10);

        basicInfo.figureName[2] = 10;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 20, 25, 45 - 10, 135 - 10);

        basicInfo.figureName[2] = 11;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 20, 25, 225 - 10, 315 - 10);


        basicInfo.figureName[2] = 12;
        figureOptIntf.pfPlotArc(&bspFigureDriver, &basicInfo, 13, 15, 225 - 10, 315 - 10);




        *figureState |= 1;
    }
    basicInfo.figureName[2] = 0;
    if ((*figureState & (1 << DRIVER_OFFLINE)) == 0) {
        basicInfo.figureName[1] = DRIVER_OFFLINE;
        basicInfo.stOrCtrX      = 700;
        basicInfo.stOrCtrY      = 60;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << DRIVER_OFFLINE)) >> DRIVER_OFFLINE) + 1);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 720, 68);
        *figureState |= (1 << DRIVER_OFFLINE);
    } else if (driverOffline && !lastDriverOffline) {

        basicInfo.figureName[1] = DRIVER_OFFLINE;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = 700;
        basicInfo.stOrCtrY      = 60;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_PINK;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << DRIVER_OFFLINE)) >> DRIVER_OFFLINE) + 1);
        *figureState |= (1 << DRIVER_OFFLINE);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 720, 68);
    } else if (!driverOffline && lastDriverOffline) {
        basicInfo.figureName[1] = DRIVER_OFFLINE;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = 700;
        basicInfo.stOrCtrY      = 60;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << DRIVER_OFFLINE)) >> DRIVER_OFFLINE) + 1);
        *figureState |= (1 << DRIVER_OFFLINE);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 720, 68);
    }

    if ((*figureState & (1 << RUDDER_OFFLINE)) == 0) {
        basicInfo.figureName[1] = RUDDER_OFFLINE;
        basicInfo.stOrCtrX      = 730;
        basicInfo.stOrCtrY      = 71;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << RUDDER_OFFLINE)) >> RUDDER_OFFLINE) + 1);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 750, 80);
        *figureState |= (1 << RUDDER_OFFLINE);
    } else if (rudderOffline && !lastRudderOffline) {

        basicInfo.figureName[1] = RUDDER_OFFLINE;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = 730;
        basicInfo.stOrCtrY      = 71;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_PINK;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << RUDDER_OFFLINE)) >> RUDDER_OFFLINE) + 1);
        *figureState |= (1 << RUDDER_OFFLINE);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 750, 80);
    } else if (!rudderOffline && lastRudderOffline) {
        basicInfo.figureName[1] = RUDDER_OFFLINE;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = 730;
        basicInfo.stOrCtrY      = 71;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << RUDDER_OFFLINE)) >> RUDDER_OFFLINE) + 1);
        *figureState |= (1 << RUDDER_OFFLINE);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 750, 80);
    }

    if ((*figureState & (1 << REMOTE_OFFLINE)) == 0) {
        basicInfo.figureName[1] = REMOTE_OFFLINE;
        basicInfo.stOrCtrX      = 610;
        basicInfo.stOrCtrY      = 30;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << REMOTE_OFFLINE)) >> REMOTE_OFFLINE) + 1);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 650, 47);
        *figureState |= (1 << REMOTE_OFFLINE);
    } else if (*pRemoteOffline && lastRemoteOffline) {

        basicInfo.figureName[1] = REMOTE_OFFLINE;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = 610;
        basicInfo.stOrCtrY      = 30;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_PINK;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << REMOTE_OFFLINE)) >> REMOTE_OFFLINE) + 1);
        *figureState |= (1 << REMOTE_OFFLINE);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 650, 47);
    } else if (!*pRemoteOffline && lastRemoteOffline) {
        basicInfo.figureName[1] = REMOTE_OFFLINE;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = 610;
        basicInfo.stOrCtrY      = 30;
        basicInfo.width         = 6;
        basicInfo.color         = FIGURE_COLOR_GREEN;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << REMOTE_OFFLINE)) >> REMOTE_OFFLINE) + 1);
        *figureState |= (1 << REMOTE_OFFLINE);
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 650, 47);
    }



    lastDriverOffline = driverOffline;
    lastRudderOffline = rudderOffline;
    lastRemoteOffline = *pRemoteOffline;
}




/*
------------------------------------------------------------------------------------------------------------------------
*/

void fireInfo(void) {
    static uint8_t* figureState          = &figureGroupState[FIRE_GROUP];

    const GimbalFlagTypeDef* pGimbalFlag = &can_handler.gimbalFlag;
    uint8_t PCState                      = pGimbalFlag->identifyFlag | (pGimbalFlag->pcOffline << 1);
    const __packed uint16_t* pHeatRemain = &referee_handler.RXMessage.power_heat_data.shooter_17mm_1_barrel_heat;
    const __packed uint16_t* pTotalHeat  = &referee_handler.RXMessage.robot_status.shooter_barrel_heat_limit;

    uint8_t bulletTotal                  = *pTotalHeat / 10;
    uint8_t bulletRemain                 = bulletTotal - (*pHeatRemain / 10);

    uint8_t shootState                   = pGimbalFlag->shootState;
	


    static uint8_t lastBulletRemain;
    static uint8_t lastBullet;
    static uint8_t lastPCState;
    static uint8_t lastShootState;

#define LEFT_UP_POINT_X    670
#define LEFT_UP_POINT_Y    600
#define RIGHT_DOWN_POINT_X 1260
#define RIGHT_DOWN_POINT_Y 400

#define PC_INSTRUCTIONS    1
#define BULLET_REMAIN      2
#define BULLET_TOTAL       3
#define TRIGGER_INFO       4

    basicInfo.figureName[0] = FIRE_GROUP;
    basicInfo.figureName[1] = 0;
    basicInfo.figureName[2] = 0;

#if 1
    if ((*figureState & 0x01) == 0) {
        basicInfo.figureName[1] = 0;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = LEFT_UP_POINT_X;
        basicInfo.stOrCtrY      = LEFT_UP_POINT_Y;
        basicInfo.width         = 5;
        basicInfo.color         = FIGURE_COLOR_WHITE;
        basicInfo.opsType       = FIGURE_OPS_ADD;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, LEFT_UP_POINT_X, RIGHT_DOWN_POINT_Y);

        basicInfo.figureName[2] = 1;
        basicInfo.stOrCtrX      = RIGHT_DOWN_POINT_X;
        basicInfo.stOrCtrY      = LEFT_UP_POINT_Y;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, RIGHT_DOWN_POINT_X, RIGHT_DOWN_POINT_Y);

        *figureState |= 1;
    }

    if ((*figureState & (1 << PC_INSTRUCTIONS)) == 0) {

        if (pGimbalFlag->identifyFlag == 1) {
            basicInfo.color = FIGURE_COLOR_GREEN;
        } else if (pGimbalFlag->pcOffline == 1) {
            basicInfo.color = FIGURE_COLOR_WHITE;
        } else {
            basicInfo.color = FIGURE_COLOR_PINK;
        }

        // 左上角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = LEFT_UP_POINT_X + 20;
        basicInfo.stOrCtrY      = LEFT_UP_POINT_Y - 10;
        basicInfo.width         = 10;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << PC_INSTRUCTIONS)) >> PC_INSTRUCTIONS) + 1);

        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, LEFT_UP_POINT_X - 80, LEFT_UP_POINT_Y + 40);


        // 右上角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 1;
        basicInfo.stOrCtrX      = RIGHT_DOWN_POINT_X - 20;
        basicInfo.stOrCtrY      = LEFT_UP_POINT_Y - 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, RIGHT_DOWN_POINT_X + 80, LEFT_UP_POINT_Y + 40);


        // 左下角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 2;
        basicInfo.stOrCtrX      = LEFT_UP_POINT_X + 20;
        basicInfo.stOrCtrY      = RIGHT_DOWN_POINT_Y + 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, LEFT_UP_POINT_X - 80, RIGHT_DOWN_POINT_Y - 40);


        // 右下角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 3;
        basicInfo.stOrCtrX      = RIGHT_DOWN_POINT_X - 20;
        basicInfo.stOrCtrY      = RIGHT_DOWN_POINT_Y + 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, RIGHT_DOWN_POINT_X + 80, RIGHT_DOWN_POINT_Y - 40);


        *figureState |= (1 << PC_INSTRUCTIONS);
    } else if (lastPCState != PCState) {
        if (pGimbalFlag->identifyFlag == 1) {
            basicInfo.color = FIGURE_COLOR_GREEN;
        } else if (pGimbalFlag->pcOffline == 1) {
            basicInfo.color = FIGURE_COLOR_WHITE;
        } else {
            basicInfo.color = FIGURE_COLOR_PINK;
        }

        // 左上角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = LEFT_UP_POINT_X + 20;
        basicInfo.stOrCtrY      = LEFT_UP_POINT_Y - 10;
        basicInfo.width         = 10;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << PC_INSTRUCTIONS)) >> PC_INSTRUCTIONS) + 1);

        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, LEFT_UP_POINT_X - 80, LEFT_UP_POINT_Y + 40);


        // 右上角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 1;
        basicInfo.stOrCtrX      = RIGHT_DOWN_POINT_X - 20;
        basicInfo.stOrCtrY      = LEFT_UP_POINT_Y - 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, RIGHT_DOWN_POINT_X + 80, LEFT_UP_POINT_Y + 40);


        // 左下角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 2;
        basicInfo.stOrCtrX      = LEFT_UP_POINT_X + 20;
        basicInfo.stOrCtrY      = RIGHT_DOWN_POINT_Y + 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, LEFT_UP_POINT_X - 80, RIGHT_DOWN_POINT_Y - 40);


        // 右下角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 3;
        basicInfo.stOrCtrX      = RIGHT_DOWN_POINT_X - 20;
        basicInfo.stOrCtrY      = RIGHT_DOWN_POINT_Y + 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, RIGHT_DOWN_POINT_X + 80, RIGHT_DOWN_POINT_Y - 40);
    }
	
	if (lastPCState != PCState) {
        if (pGimbalFlag->identifyFlag == 1) {
            basicInfo.color = FIGURE_COLOR_GREEN;
        } else if (pGimbalFlag->pcOffline == 1) {
            basicInfo.color = FIGURE_COLOR_WHITE;
        } else {
            basicInfo.color = FIGURE_COLOR_PINK;
        }

        // 左上角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = LEFT_UP_POINT_X + 20;
        basicInfo.stOrCtrY      = LEFT_UP_POINT_Y - 10;
        basicInfo.width         = 10;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << PC_INSTRUCTIONS)) >> PC_INSTRUCTIONS) + 1);

        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, LEFT_UP_POINT_X - 80, LEFT_UP_POINT_Y + 40);


        // 右上角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 1;
        basicInfo.stOrCtrX      = RIGHT_DOWN_POINT_X - 20;
        basicInfo.stOrCtrY      = LEFT_UP_POINT_Y - 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, RIGHT_DOWN_POINT_X + 80, LEFT_UP_POINT_Y + 40);


        // 左下角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 2;
        basicInfo.stOrCtrX      = LEFT_UP_POINT_X + 20;
        basicInfo.stOrCtrY      = RIGHT_DOWN_POINT_Y + 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, LEFT_UP_POINT_X - 80, RIGHT_DOWN_POINT_Y - 40);


        // 右下角的指示灯
        basicInfo.figureName[1] = PC_INSTRUCTIONS;
        basicInfo.figureName[2] = 3;
        basicInfo.stOrCtrX      = RIGHT_DOWN_POINT_X - 20;
        basicInfo.stOrCtrY      = RIGHT_DOWN_POINT_Y + 10;
        figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, RIGHT_DOWN_POINT_X + 80, RIGHT_DOWN_POINT_Y - 40);
    }
	


#endif
    if (bulletRemain != lastBulletRemain || ((*figureState & (1 << BULLET_REMAIN)) >> BULLET_REMAIN) == 0) {
        basicInfo.figureName[1] = BULLET_REMAIN;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = 1300;
        basicInfo.stOrCtrY      = 550;
        basicInfo.width         = 3;

        if (bulletRemain < 0.5f * bulletTotal) {
            basicInfo.color = FIGURE_COLOR_ORANGE;
        } else if (bulletRemain < 0.25f * bulletTotal) {
            basicInfo.color = FIGURE_COLOR_PINK;
        } else {
            basicInfo.color = FIGURE_COLOR_CYAN;
        }
        basicInfo.opsType = (FigureOpsEnum)(((*figureState & (1 << BULLET_REMAIN)) >> BULLET_REMAIN) + 1);
        *figureState |= (1 << BULLET_REMAIN);
        figureOptIntf.pfPrintInt(&bspFigureDriver, &basicInfo, 20, bulletRemain);
    }
    if (bulletTotal != lastBullet || ((*figureState & (1 << BULLET_TOTAL)) >> BULLET_TOTAL) == 0) {
        basicInfo.figureName[1] = BULLET_TOTAL;
        basicInfo.figureName[2] = 0;
        basicInfo.stOrCtrX      = 1300;
        basicInfo.stOrCtrY      = 450;
        basicInfo.width         = 2;
        basicInfo.color         = FIGURE_COLOR_YELLOW;
        basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << BULLET_TOTAL)) >> BULLET_TOTAL) + 1);
        *figureState |= (1 << BULLET_TOTAL);
        figureOptIntf.pfPrintInt(&bspFigureDriver, &basicInfo, 20, bulletTotal);
    }

    if (lastShootState != shootState) {
        if (lastShootState >= 3 && shootState < 3) {
			basicInfo.color = FIGURE_COLOR_WHITE;
        } else if (lastShootState < 3 && shootState >= 3) {
			basicInfo.color = FIGURE_COLOR_PURPLE;
			
        }
		
		basicInfo.figureName[0] = FIRE_GROUP;
            basicInfo.figureName[1] = TRIGGER_INFO;
            basicInfo.figureName[2] = 0;
            basicInfo.stOrCtrX      = 960 - 10;
            basicInfo.stOrCtrY      = 540 - 10;
            basicInfo.width         = 5;
            basicInfo.layer         = 0;
            basicInfo.opsType       = (FigureOpsEnum)(((*figureState & (1 << TRIGGER_INFO)) >> TRIGGER_INFO) + 1);
            *figureState |= (1 << TRIGGER_INFO);
            figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 960 + 10, 540 + 10);

            basicInfo.figureName[2] = 1;
            basicInfo.stOrCtrX      = 960 + 10;
            basicInfo.stOrCtrY      = 540 - 10;
            figureOptIntf.pfPlotLine(&bspFigureDriver, &basicInfo, 960 - 10, 540 + 10);
    }





    lastPCState      = PCState;
    lastBulletRemain = bulletRemain;
    lastBullet       = bulletTotal;
	lastShootState   = shootState;
}



/*
------------------------------------------------------------------------------------------------------------------------
*/

void offlineDisplay(void) {
    static uint8_t* figureState = &figureGroupState[OFFLINE_DISPLAY_GROUP];

#define CAP_BIT     0
#define YAW_BIT     1
#define PITCH_BIT   2
#define CAN1_BIT    3
#define REFEREE_BIT 4

    const GimbalFlagTypeDef* pGimbalFlag = &can_handler.gimbalFlag;

    uint8_t* pCapOffline                 = &cap_handler.cap_check.OffLineFlag;
    uint8_t yawOffline                   = pGimbalFlag->yawOffline;
    uint8_t pitchOffline                 = pGimbalFlag->pitchOffline;
    uint8_t can1Offline                  = pGimbalFlag->can1Offline;
    uint8_t* refereeOffline              = &referee_handler.referee_check.OffLineFlag;

    __packed union {
        uint8_t errByte;
        __packed struct {
            uint32_t capOffline     : 1;
            uint32_t yawOffline     : 1;
            uint32_t pitchOffline   : 1;
            uint32_t can1Offline    : 1;
            uint32_t refereeOffline : 1;
        } errBit;
    } errCode;

    static uint8_t lastErrCode;

    errCode.errBit.capOffline     = *pCapOffline;
    errCode.errBit.yawOffline     = yawOffline;
    errCode.errBit.pitchOffline   = pitchOffline;
    errCode.errBit.can1Offline    = can1Offline;
    errCode.errBit.refereeOffline = *refereeOffline;

    if (errCode.errByte != lastErrCode) {
        basicInfo.figureName[0] = OFFLINE_DISPLAY_GROUP;
        basicInfo.figureName[1] = 0;
        basicInfo.figureName[2] = 0;
        basicInfo.layer         = 0;
        basicInfo.opsType       = (FigureOpsEnum)(*figureState + 1);
        *figureState            = 1;
        basicInfo.width         = 4;
        basicInfo.stOrCtrX      = 1500;
        basicInfo.stOrCtrY      = 800;
        basicInfo.color         = FIGURE_COLOR_PINK;
        figureOptIntf.pfPrintInt(&bspFigureDriver, &basicInfo, 20, errCode.errByte);
    }

    lastErrCode = errCode.errByte;
}

/*
------------------------------------------------------------------------------------------------------------------------
*/




/*
------------------------------------------------------------------------------------------------------------------------
*/


/**
 *@brief UIHandler初始化
 *
 */
void bspUIHandlerInit(void) {
    uiHandler.lock = xSemaphoreCreateMutex();
    if (uiHandler.lock == NULL) {
        // can't create mutex
        return;
    }
    /* 2,Init  queue                            */
    uiHandler.figureQueuingQueueInfo.queueHandle = xQueueCreate(UI_QUEUE_MAX_QUQUING, sizeof(FigureQueuingItemTypeDef));
    uiHandler.sendQueueInfo.queueHandle          = xQueueCreate(UI_QUEUE_MAX_SEND, sizeof(SendItemTypeDef));

    if (uiHandler.figureQueuingQueueInfo.queueHandle == NULL || uiHandler.sendQueueInfo.queueHandle == NULL) {
        // can't create handler_queue

        vSemaphoreDelete(uiHandler.lock);
        uiHandler.lock = NULL;
        return;
    }

    /* 3,Init  array                            */
    uiHandler.figureQueuingQueueInfo.queueLen  = UI_QUEUE_MAX_QUQUING;
    uiHandler.figureQueuingQueueInfo.queueUsed = 0;
    uiHandler.figureQueuingQueueInfo.queueFree = UI_QUEUE_MAX_QUQUING;
    uiHandler.sendQueueInfo.queueLen           = UI_QUEUE_MAX_SEND;
    uiHandler.sendQueueInfo.queueUsed          = 0;
    uiHandler.sendQueueInfo.queueFree          = UI_QUEUE_MAX_SEND;
    /* 4,Init  handler thread                   */

    if (pdPASS != xTaskCreate((TaskFunction_t)figurePlotThread, "figurePlotThread", UI_STK_SIZE_PLOT,
                              &uiHandler.figurePlotThreadInfo, UI_TASK_PRIO_PLOT,
                              &uiHandler.figurePlotThreadInfo.taskHandle) ||
        pdPASS != xTaskCreate((TaskFunction_t)figureSendThread, "figureSendThread", UI_STK_SIZE_SEND,
                              &uiHandler.figureSendThreadInfo, UI_TASK_PRIO_SEND,
                              &uiHandler.figureSendThreadInfo.taskHandle) ||
        pdPASS != xTaskCreate((TaskFunction_t)pointCalculate, "PointCalculate", UI_STK_SIZE_POINT,
                              &uiHandler.figurePointThreadInfo, UI_TASK_PRIO_POINT,
                              &uiHandler.figurePointThreadInfo.taskHandle)) {
        vSemaphoreDelete(uiHandler.lock);
        uiHandler.lock = NULL;

        vQueueDelete(uiHandler.figureQueuingQueueInfo.queueHandle);
        vQueueDelete(uiHandler.sendQueueInfo.queueHandle);
        return;
    }
    /* 5, Init drive                            */

    // 5.1 bspFigureDriver
    figureOptIntf.pfInit(&bspFigureDriver, uiHandler.processData.dataBuf, &uiHandler.processData.figureData,
                         &uiHandler.processData.figureDel, bspUIHandlerFigureQueuing);

    // 5.2 bspUSARTDriver
    bsp_usart_driver_init(&bspUSARTDriver, bspUIHandlerUSARTCallback);

    uiHandler.figurePlotThreadInfo.notCreated = 0;
    uiHandler.figureSendThreadInfo.notCreated = 0;
}

/*
------------------------------------------------------------------------------------------------------------------------
*/
/**
 *@brief 图形排队队列
 *
 * @param figureData
 */
void bspUIHandlerFigureQueuing(FigureDataTypeDef* figureData) {
    if (uiHandler.figureQueuingQueueInfo.queueHandle == NULL) {
        return;
    }
    xQueueSend(uiHandler.figureQueuingQueueInfo.queueHandle, (void*)figureData, portMAX_DELAY); // 阻塞
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 图形绘制线程
 *
 * @param argument
 */
void figurePlotThread(void const* argument) {
    static uint32_t figurePlotThreadDWTCnt;
    vTaskDelay(500);

    const KeyList_e resetKey         = KEY_Z;
    const KeyAction_e resetKeyAction = KeyAction_CLICK;



    clearScreen();

    for (;;) {

        if (remote_handler.pf_getKeyMouseAction(resetKey, resetKeyAction)) {
            clearScreen();
        }

        memset(&basicInfo, 0, sizeof(basicInfo));

        plotFrameworkLine();
        plotGear();
        plotCapacitanceVoltage();
        plotPowerData();
        plotSpeedometer();
        plotGyroSpeed();
        plotHorizonLine();
        offlineWorning();
        fireInfo();
        offlineDisplay();

        uiHandler.processData.FPS = 1.0f / DWT_GetDeltaT(&figurePlotThreadDWTCnt);
    }
}


/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 图形发送线程
 *
 * @param argument
 */
void figureSendThread(void const* argument) {


    FigureDataTypeDef figureTemp;
    FigureDeleteTypeDef figureDelTemp;
    BaseType_t xResult;
    static uint32_t figureSendThreadDWTCnt;


    for (;;) {
        // 获取消息队列
        xResult = xQueueReceive(uiHandler.figureQueuingQueueInfo.queueHandle, &figureTemp,
                                portMAX_DELAY); // 阻塞

        if (pdPASS == xResult) {

            if (figureTemp.color == FIGURE_COLOR_DEL) {


                // 发送图形删除消息
                figureDelTemp.deleteType = (FigureDelEnum)figureTemp.opsType;
                figureDelTemp.layer      = figureTemp.layer;
                bspUIHandlerRefereeMsgPack((uint8_t*)&figureDelTemp, uiHandler.processData.delDataBuf,
                                           sizeof(figureDelTemp), FIGURE_CMD_ID_DEL);

                // 串口发送
                bspUSARTDriver.pf_write_DMA(&UI_USART, uiHandler.processData.delDataBuf, sizeof(figureDelTemp) + 15);
                vTaskDelay(33);

            } else if (figureTemp.figureType != FIGURE_STRING) {

                // 发送图形绘制消息
                memcpy(&uiHandler.processData.figureBuf[uiHandler.processData.figureIndex++], &figureTemp,
                       sizeof(FigureDataTypeDef));
                if (uiHandler.processData.figureIndex >= 7) {
                    // 发送图形消息
                    bspUIHandlerRefereeMsgPack((uint8_t*)uiHandler.processData.figureBuf, uiHandler.processData.dataBuf,
                                               sizeof(figureTemp) * 7, FIGURE_CMD_ID_PLOT_7);
                    uiHandler.processData.figureIndex     = 0;

                    uiHandler.processData.figureUpdateFPS = DWT_GetDeltaT(&figureSendThreadDWTCnt);

                    // 串口发送

                    bspUSARTDriver.pf_write_DMA(&UI_USART, uiHandler.processData.dataBuf,
                                                sizeof(FigureDataTypeDef) * 7 + 15);
                    vTaskDelay(35);
                }
            }
        }
    }
}


/*
------------------------------------------------------------------------------------------------------
*/

void pointCalculate(void* argument) {
    vTaskDelay(500);

    const __packed float* pitchAngle = &can_handler.gimbalFlag.pitchAngle;

    for (;;) {



#define HORIZON_LINE_1 0
#define HORIZON_LINE_2 1
#if CHASSIS == OMNI_CHASSIS_NEO
        float cameraHigh = (169 * arm_sin_f32(*pitchAngle + 0.3583160954241944f) + 361) / 1000;
#elif CHASSIS == RUDDER_CHASSIS
        float cameraHigh = (160 * arm_sin_f32(*pitchAngle + 0.442615f) + 361) / 1000;
#endif

        plotHorizonPoint(POINT_1_X, POINT_1_Y, cameraHigh, &point1X, &point1Y);
        plotHorizonPoint(POINT_2_X, POINT_2_Y, cameraHigh, &point2X, &point2Y);
        plotHorizonPoint(POINT_1_X, -POINT_1_Y, cameraHigh, &point3X, &point3Y);
        plotHorizonPoint(POINT_2_X, -POINT_2_Y, cameraHigh, &point4X, &point4Y);
        vTaskDelay(30);
    }
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief UI数据打包成裁判系统消息
 *
 * @param pDataWithoutPack
 * @param pDataOut
 * @param dataLen
 * @param subCmd
 */
static void bspUIHandlerRefereeMsgPack(uint8_t* pDataWithoutPack, uint8_t* pDataOut, uint16_t dataLen,
                                       uint16_t subCmd) {

    static uint8_t seqcount;
    const __packed uint8_t* const pSelfID = &referee_handler.RXMessage.robot_status.robot_id;

    // 1.帧头 ------------------------------------------------------------------
    FrameHeaderTypeDef frameHeaderTemp;
    // 1.1 SOF
    frameHeaderTemp.sof       = 0xA5;
    // 1.2 数据长度
    frameHeaderTemp.dataLenth = dataLen + sizeof(InteractiveHeaderTypeDef);
    // 1.3 序列号
    frameHeaderTemp.seq       = seqcount++;
    // 1.4 CRC8
    append_crc8_check_sum((uint8_t*)&frameHeaderTemp, sizeof(frameHeaderTemp));

    // 2.命令ID ----------------------------------------------------------------
    uint16_t cmdID = 0x0301;


    // 2.交互头 -----------------------------------------------------------------
    InteractiveHeaderTypeDef interactiveHeaderTemp;
    // 2.1 接受者ID
    interactiveHeaderTemp.receiverID = *pSelfID + 0x100;
    // 2.2 发送者ID
    interactiveHeaderTemp.senderID   = *pSelfID;
    // 2.3 子命令ID
    interactiveHeaderTemp.subCmdID   = subCmd;


    // 3.数据体 -----------------------------------------------------------------
    memcpy(pDataOut, &frameHeaderTemp, sizeof(frameHeaderTemp));
    memcpy(pDataOut + sizeof(frameHeaderTemp), &cmdID, sizeof(cmdID));
    memcpy(pDataOut + sizeof(frameHeaderTemp) + sizeof(cmdID), &interactiveHeaderTemp, sizeof(interactiveHeaderTemp));
    memcpy(pDataOut + sizeof(frameHeaderTemp) + sizeof(cmdID) + sizeof(interactiveHeaderTemp), pDataWithoutPack,
           dataLen);


    // 4. CRC16 ----------------------------------------------------------------
    append_crc16_check_sum(pDataOut, dataLen + sizeof(frameHeaderTemp) + sizeof(interactiveHeaderTemp) + 4);
}


static inline int8_t bspUIHandlerUSARTCallback(uint8_t* data) { return *data; }

/*
------------------------------------------------------------------------------------------------------------------------
*/

float rawPoint[3]        = {0};
float RPitch[9]          = {0};
float pointTransPitch[3] = {0};
float RYaw[9]            = {0};
float pointTrans[3]      = {0};
float K[9]               = {
    9.716036278025330e+02, 0, 1.267488580279745e+03, 0, 9.695541514542653e+02, 8.090838685197858e+02, 0, 0, 1};
float rawResult[3] = {0};
float result[3]    = {0};


void plotHorizonPoint(float x, float y, float z, float* resultX, float* resultY) {
    static arm_matrix_instance_f32 rawPointM;
    static arm_matrix_instance_f32 RPitchM;
    static arm_matrix_instance_f32 RYawM;
    static arm_matrix_instance_f32 pointTransPitchM;
    static arm_matrix_instance_f32 pointTransM;
    static arm_matrix_instance_f32 K_M;
    static arm_matrix_instance_f32 rawResultM;
    static arm_matrix_instance_f32 resultM;

    // 初始化矩阵
    arm_mat_init_f32(&rawPointM, 3, 1, rawPoint);
    arm_mat_init_f32(&RPitchM, 3, 3, RPitch);
    arm_mat_init_f32(&RYawM, 3, 3, RYaw);
    arm_mat_init_f32(&pointTransPitchM, 3, 1, pointTransPitch);
    arm_mat_init_f32(&pointTransM, 3, 1, pointTrans);
    arm_mat_init_f32(&K_M, 3, 3, K);
    arm_mat_init_f32(&rawResultM, 3, 1, rawResult);
    arm_mat_init_f32(&resultM, 3, 1, result);

    rawPoint[0] = x;
    rawPoint[1] = y;
    rawPoint[2] = z;
#if 0	
    RPitch[0]   = arm_cos_f32(gimbalHandler.gimbalData.motorData_interface.PitchRealAngle - 0.32510978f);
    RPitch[2]   = -arm_sin_f32(gimbalHandler.gimbalData.motorData_interface.PitchRealAngle - 0.32510978f);
#endif
    RPitch[0] = arm_cos_f32(can_handler.gimbalFlag.pitchAngle);
    RPitch[2] = -arm_sin_f32(can_handler.gimbalFlag.pitchAngle);
    RPitch[4] = 1;
    RPitch[6] = -RPitch[2];
    RPitch[8] = RPitch[0];

    RYaw[0] = arm_cos_f32(-chassisHandler.chassisData.chassis_controlData.control_motorData.YawRealAngle);
    RYaw[1] = -arm_sin_f32(-chassisHandler.chassisData.chassis_controlData.control_motorData.YawRealAngle);
    RYaw[3] = -RYaw[1];
    RYaw[4] = RYaw[0];
    RYaw[8] = 1;

    arm_mat_mult_f32(&RPitchM, &rawPointM, &pointTransPitchM); // 先绕pitch轴旋转
    arm_mat_mult_f32(&RYawM, &pointTransPitchM, &pointTransM); // 再绕yaw轴旋转
    float tempX, tempY, tempZ;
    tempX         = -pointTrans[1];
    tempY         = -pointTrans[2];
    tempZ         = pointTrans[0];
    pointTrans[0] = tempX;
    pointTrans[1] = tempY;
    pointTrans[2] = tempZ;
    arm_mat_mult_f32(&K_M, &pointTransM, &rawResultM); // 乘以K矩阵

    float k = 1.0f / rawResult[2]; // 归一化
    rawResult[0] *= k;             // 归一化
    rawResult[1] *= k;             // 归一化

    rawResult[0] *= 1920.0f / 2560;
    rawResult[1] *= 1080.0f / 1600;


    *resultX = rawResult[0];
    *resultY = rawResult[1];
}
