/******************************** Copyright (h)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_remote_handler.h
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
#ifndef __BSP_REMOTE_HANDLER_H
#define __BSP_REMOTE_HANDLER_H





/************************************头文件*******************************************/
#include "DR16/bsp_DR16_driver.h"
#include "Freertos.h"
#include "ImageTransmissionLink/bsp_ImgTmnLink_driver.h"
#include "USART/bsp_usart_driver.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#define DR16_EN 1 
#define IMGLINK_EN 2

#define REMOTE  DR16_EN

/************************************宏定义*******************************************/
#if REMOTE == DR16_EN
#define REMOTE_HUART            &huart3

#else
#define REMOTE_HUART            &huart6 //图传链路
#endif


#define KEYMOUSE_AMOUNT         27 // 键盘鼠标总和：18个键 + 遥控器拨轮 2个 + 左边拨杆2个。
#define TIME_KeyMouse_Press     4  // 超过该时间视为 按下 防抖
////时间处于两者之间，为单击。
#define TIME_KeyMouse_LongPress 150 // 超过该时间视为 长按 14ms一次

/***********************************接口数据声明**************************************/
// 遥控拨杆位置选项,s1、s2均适用。
typedef enum {
    RemotePole_UP   = 1, // 上
    RemotePole_MID  = 3, // 中
    RemotePole_DOWN = 2  // 下
} RemotePole_e;

typedef enum {
    RemotePole_Left   = 0, // 左
    RemotePole_Mid    = 1, // 中
    RemotePole_Right  = 2  // 右
} ImgTmmLinkPole_e;
   
typedef enum {
    // 与DR16_Export_data.KeyMouse 的flag位一一对应
    KEY_W = 0,
    KEY_S = 1,
    KEY_A,
    KEY_D,
    KEY_SHIFT,
    KEY_CTRL,
    KEY_Q,
    KEY_E,
    KEY_R,
    KEY_F,
    KEY_G,
    KEY_Z,
    KEY_X,
    KEY_C,
    KEY_V,
    KEY_B,
    MOUSE_Left,
    MOUSE_Right,
    MOUSE_MID,    //滚轮中建
    DialWheel_Up,
    DialWheel_Down,
    poleLeft_Up,
    poleLeft_Down,
    KEY_PAUSE,  //中左按钮
    KEY_FUNC,  //左上按钮
    KEY_REV,   //右上按钮
    KEY_TRIGGER, //右边按键
		
} KeyList_e;

typedef enum {

    KeyAction_PRESS,
    KeyAction_SHORT_PRESS,
    KeyAction_LONG_PRESS,
    KeyAction_CLICK,
    KeyAction_SWITCH,
} KeyAction_e; // 鼠标键盘（键）事件类型。

typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 离线故障标志
} remote_check_t;
#if REMOTE == DR16_EN
typedef __packed union {
    uint8_t cmdCode[8];
    __packed struct {
        uint32_t ch0        : 11; // 1Byte 3Bit
        uint32_t ch1        : 11; // 2Byte 6Bit
        uint32_t ch2        : 11; // 4Byte 1Bit
        uint32_t ch4        : 11; // 5Byte 4Bit
        uint32_t s1         : 2;  // 5Byte 6Bit

        uint32_t keyW       : 1; // 5Byte 7Bit
        uint32_t keyA       : 1; // 6Byte
        uint32_t keyS       : 1; // 6Byte 1Bit
        uint32_t keyD       : 1; // 6Byte 2Bit
        uint32_t keyShift   : 1; // 6Byte 3Bit
        uint32_t keyZ       : 1; // 6Byte 4Bit
        uint32_t keyC       : 1; // 6Byte 5Bit
        uint32_t keyG       : 1; // 6Byte 6Bit
        uint32_t keyV       : 1; // 6Byte 7Bit
        uint32_t keyF       : 1; // 7Byte
        uint32_t keyB       : 1; // 7Byte 1Bit
    } cmdData;
} RemoteCommandTypeDef;
#else
typedef __packed union {
    uint8_t cmdCode[8];
    __packed struct {
        uint32_t ch0        : 11; // 1Byte 3Bit
        uint32_t ch1        : 11; // 2Byte 6Bit
        uint32_t ch2        : 11; // 4Byte 1Bit
        uint32_t dial        : 11; // 5Byte 4Bit
        uint32_t gear         : 2;  // 5Byte 6Bit

        uint32_t keyW       : 1; // 5Byte 7Bit
        uint32_t keyA       : 1; // 6Byte
        uint32_t keyS       : 1; // 6Byte 1Bit
        uint32_t keyD       : 1; // 6Byte 2Bit
        uint32_t keyShift   : 1; // 6Byte 3Bit
        uint32_t keyZ       : 1; // 6Byte 4Bit
        uint32_t keyC       : 1; // 6Byte 5Bit
        uint32_t keyG       : 1; // 6Byte 6Bit
        uint32_t keyR       : 1; // 6Byte 7Bit
        uint32_t keyE       : 1; // 7Byte
        uint32_t keyB       : 1; // 7Byte 1Bit
				
        uint32_t KeyRev    : 1;   // 7Byte 3Bit
		uint32_t KeyPause   : 1;   // 7Byte 4Bit
		uint32_t keyX       : 1; // 7Byte 5Bit
    } cmdData;
} RemoteCommandTypeDef;

#endif

typedef struct {
    RemoteCommandTypeDef remoteCommand;
    DR16_t DR16;
    ImgLinkCommand_t ImgTmnLinkData;
    struct {
        uint32_t Press_Flag;                 // 键鼠按下标志
        uint32_t Short_Press_Flag;           // 键鼠短按标志
        uint32_t Long_Press_Flag;            // 键鼠长按标志
        uint32_t Switch_Flag;                // 键鼠开关标志
        uint32_t Click_Flag;                 // 键鼠点击标志
        uint32_t PressTime[KEYMOUSE_AMOUNT]; // 键鼠按下持续时间
    } KeyMouse;

} remote_useData_t; // 供其他文件使用的输出数据。


typedef struct {
    // 线程是否初始化的标志位
    uint8_t initFlag;

    // 任务运行的时间
   TaskHandle_t rxThreadHandle;
	
    float runTime_rxThread;
    // 用到的全局变量
    remote_useData_t remote_UseData;
    remote_check_t remote_check;

    // 所用消息队列

		QueueHandle_t rxQueueHandle;
    QueueHandle_t SendQueueHandle;
    // 任务句柄



    // 函数指针
    int8_t (*pf_init)(void);
    bool (*pf_getKeyMouseAction)(uint8_t keyMouse, KeyAction_e Action);
    bool (*pf_setKeyMouseAction)(uint8_t keyMouse, KeyAction_e Action);
    bool (*pf_cleanKeyMouseAction)(uint8_t keyMouse, KeyAction_e Action);
    void (*pf_cleanAllKeyMouseAction)(void);
    bool (*pf_getPoleAction)(uint8_t Pole_postion, uint8_t Pole_value);
    void (*pf_check)(void);
    int8_t (*pf_remote_IRQHandler)(void);
    int8_t (*pf_ImgLink_IRQHandler)(void);
} bsp_remote_handler_t;

extern bsp_remote_handler_t remote_handler;


/***********************************接口函数声明**************************************/

int8_t bsp_remote_handler_IRQHandler_ImgLink(void);
int8_t bsp_remote_handler_IRQHandler(void);
/*************************************************************************************/



#endif // __BSP_REMOTE_HANDLER_H
