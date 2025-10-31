/**
 ***********************************************************************************************************************
 * @file           : Bsp-UI-Handler.h
 * @brief          : UI处理线程头文件
 * @author         : 李嘉豪
 * @date           : 2025-5-14
 ***********************************************************************************************************************
 * @attention
 *
 * UI绘制和发送
 *
 ***********************************************************************************************************************
 **/




/* Define to prevent recursive inclusion -----------------------------------------------------------------------------*/

#ifndef BSP_UI_HANDLER_H
#define BSP_UI_HANDLER_H




/*-------- includes --------------------------------------------------------------------------------------------------*/

#include "../Referee/Bsp-Figure-Driver.h"
#include "../USART/bsp_usart_driver.h"
#include "Freertos.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"


/*-------- define ----------------------------------------------------------------------------------------------------*/

#define UI_BUF_LEN        128
#define DEL_BUF_LEN       32

#define FRAME_WORK_GROUP  0  // 框架组
#define CAPCITITOR_GROUP  1  // 电容器组
#define GEAR_GROUP        2  // 功能开关组
#define POWER_GROUP       3  // 功率表
#define SPEEDOMETER_GROUP 4  // 速度表
#define GYRO_SPEED_GROUP  5  // 转速表
#define HORIZON_GROUP     6  // 水平仪组
#define OFFLINE_GROUP     7  // 离线组
#define FIRE_GROUP        8  // 开火组
#define OFFLINE_DISPLAY_GROUP 9 // 离线显示组
#define GROPU_QUANTITY    10 // 组数量




/*-------- typedef ---------------------------------------------------------------------------------------------------*/

typedef struct {
    TaskHandle_t taskHandle;         /*任务句柄*/
    UBaseType_t minStackSpaceRemain; /*应用栈最小剩余空间*/
    uint8_t notCreated;              /*应用是否创建*/
    float processingTime;            /*应用处理时间*/
} ThreadInfoTypeDef;

typedef struct {
    QueueHandle_t queueHandle; /*应用队列句柄*/
    uint32_t queueLen;         /*应用队列长度*/
    uint16_t queueUsed;        /*应用队列使用量*/
    uint16_t queueFree;        /*应用队列空闲量*/
} QueueInfoTypeDef;

typedef struct {
    uint8_t dataBuf[UI_BUF_LEN]; /*数据缓冲区*/
    uint8_t delDataBuf[DEL_BUF_LEN];
    FigureDataTypeDef figureBuf[7]; /*图形缓存*/
    uint8_t figureIndex;            /*图形缓存索引*/

    FigureDataTypeDef figureData;               /*当前正在绘制的图形数据*/
    FigureDeleteTypeDef figureDel;              /*删除图形数据*/
    InteractiveHeaderTypeDef interactiveHeader; /*交互头部数据*/
    uint16_t dataLen;                           /*数据长度*/
    uint8_t robotID;                            /*机器人ID*/

    float FPS;             /*帧率*/
    float figureUpdateFPS; /*图形更新帧率*/
} ProcessDataTypeDef;

typedef struct {
    ThreadInfoTypeDef figurePlotThreadInfo; /*图形绘制任务信息*/
    ThreadInfoTypeDef figureSendThreadInfo; /*图形发送任务信息*/
    ThreadInfoTypeDef figurePointThreadInfo;
    QueueInfoTypeDef figureQueuingQueueInfo; /*图形排队队列*/
    QueueInfoTypeDef sendQueueInfo;          /*图形发送队列*/
    QueueHandle_t lock;                      /*互斥锁*/
    ProcessDataTypeDef processData;          /*处理数据*/
} UIHandlerTypeDef;





/*-------- macro -----------------------------------------------------------------------------------------------------*/





/*-------- variables -------------------------------------------------------------------------------------------------*/





/*-------- function prototypes ---------------------------------------------------------------------------------------*/

void bspUIHandlerInit(void);




#endif /* BSP_UI_HANDLER_H */
