/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_remote_handler.c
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
#include "bsp_dwt.h"
#include "bsp_remote_handler.h"


/************************************宏定义*******************************************/
#define REMOTE_TASK_PRIO_RX osPriorityAboveNormal // 优先级
#define REMOTE_STK_SIZE_RX  192                   // 任务堆栈大小

/***********************************数据声明******************************************/

static uint32_t DWT_CNT_txThread;

/***********************************函数声明******************************************/
int8_t bsp_usart_driver_send(uint8_t* pData);
int8_t bsp_remote_driver_usartInit(void);
int8_t bsp_remote_driver_usartDeInit(void);
int8_t bsp_remote_hanlder_IRQHandler(void);

static void Remote_rxThread(void* const argument);
static void KeyMouseFlag_Update(remote_useData_t* remoteData);

int8_t bsp_remote_handler_init(void* const argument);
bool GetKeyMouseAction(uint8_t KeyMouse, KeyAction_e Action);
bool GetPoleAction(uint8_t Pole_postion, uint8_t Pole_value);
bool CleanKeyMouseAction(uint8_t keyMouse, KeyAction_e Action);
void bsp_remote_handler_onlineCheck(void);
void CleanAllKeyMouseWitch(void);
bool SetKeyMouseAction(uint8_t keyMouse, KeyAction_e Action);

uint8_t DR16_DataCheck(DR16_t* DR16);
int8_t bsp_DR16_driver_updateFromGimbal(DR16_t* DR16, RemoteCommandTypeDef* p_remoteCommand);
int8_t bsp_ImgTmnLink_driver_updateFromGimbal(ImgLinkCommand_t* ImgLinkData, RemoteCommandTypeDef* p_remoteCommand);
/***********************************全局变量******************************************/
bsp_remote_handler_t remote_handler = {
    .initFlag                  = false,
    .rxThreadHandle            = NULL,
    .pf_init                   = bsp_remote_handler_init,
    .pf_getKeyMouseAction      = GetKeyMouseAction,
    .pf_setKeyMouseAction      = SetKeyMouseAction,
    .pf_cleanKeyMouseAction    = CleanKeyMouseAction,
    .pf_cleanAllKeyMouseAction = CleanAllKeyMouseWitch,
    .pf_getPoleAction          = GetPoleAction,
    .pf_check                  = bsp_remote_handler_onlineCheck,
};

/***********************************函数定义******************************************/


/**
 * @brief  遥控器处理初始化
 * @param  void
 * @retval 0 初始化成功
 */
int8_t bsp_remote_handler_init(void* const argument) {

    if (false != remote_handler.initFlag) {
        return 0;
    }
    /* 1,Init  mutex                            */

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)Remote_rxThread, "remote_txThreadhandle", REMOTE_STK_SIZE_RX, argument,
                              REMOTE_TASK_PRIO_RX, &remote_handler.rxThreadHandle)) {
        return 0;
    }

    /* 5, Init drive                            */


    remote_handler.initFlag = true;

    return 0;
}


/**
 *@brief 遥控器处理任务
 *
 * @param argument
 */
static void Remote_rxThread(void* argument) {
    BaseType_t xResult;
    QueueHandle_t* QueueHandle = (QueueHandle_t*)argument;
    while (1) {
        // 获取消息队列
        xResult = xQueueReceive(*QueueHandle, &remote_handler.remote_UseData.Remote_Can.cmdCode, portMAX_DELAY); // 挂起
        if (pdPASS == xResult) {
            // 对消息进行处理
#if REMOTE == DR16_EN
            bsp_DR16_driver_updateFromGimbal(&remote_handler.remote_UseData.DR16,
                                             &(remote_handler.remote_UseData.Remote_Can));
            DR16_DataCheck(&remote_handler.remote_UseData.DR16);
#else
            bsp_ImgTmnLink_driver_updateFromGimbal(&remote_handler.remote_UseData.ImgTmnLinkData,
                                                   &remote_handler.remote_UseData.Remote_Can);
#endif
            KeyMouseFlag_Update(&remote_handler.remote_UseData);

            // 帧率统计，数据更新标志位
            remote_handler.remote_check.InfoUpdateFrame++;
            remote_handler.remote_check.InfoUpdateFlag = 1;
            remote_handler.rxQueneLen_wait             = uxQueueMessagesWaiting(*QueueHandle);
            remote_handler.rxQueneLen_idle             = uxQueueSpacesAvailable(*QueueHandle);
            remote_handler.runTime_rxThread            = DWT_GetDeltaT((void*)&DWT_CNT_txThread);
        }
    }
}

/**
 *@brief
 *
 * @param remoteValue
 * @param remoteMaxValue
 * @param remoteMinValue
 * @param upFlag
 * @param downFlag
 */
void remoteValueTokeyMouseFlag(int16_t remoteValue, int16_t remoteMaxValue, int16_t remoteMinValue, uint8_t* upFlag,
                               uint8_t* downFlag) {
    if (remoteValue > remoteMaxValue) {
        *upFlag   = 1;
        *downFlag = 0;
    } else if (remoteValue < remoteMinValue) {
        *upFlag   = 0;
        *downFlag = 1;
    } else {
        *upFlag   = 0;
        *downFlag = 0;
    }
}

/**
 * @Data    2021/3/30
 * @brief   键盘标志位更新
 * @param   void
 * @retval  void
 */
/**
 * @Data    2021/3/30
 * @brief   键盘标志位更新
 * @param   void
 * @retval  void
 */
static void KeyMouseFlag_Update(remote_useData_t* remoteData) {

#if REMOTE == DR16_EN
    uint8_t dialWheelUp   = 0;
    uint8_t dialWheelDown = 0;
    uint8_t polelLeftUp   = GetPoleAction(remoteData->DR16.rc.PoleLeft, RemotePole_UP);
    uint8_t polelLeftDown = GetPoleAction(remoteData->DR16.rc.PoleLeft, RemotePole_DOWN);
    remoteValueTokeyMouseFlag(remoteData->DR16.rc.Dial_Wheel, 200, -200, &dialWheelUp, &dialWheelDown);

    uint32_t KeyMouse = (uint32_t)remoteData->DR16.keyBoard.key_code | remoteData->DR16.mouse.keyLeft << MOUSE_Left |
                        remoteData->DR16.mouse.keyRight << MOUSE_Right | dialWheelUp << DialWheel_Up |
                        dialWheelDown << DialWheel_Down | polelLeftUp << polelLeft_Up |
                        polelLeftDown << polelLeft_Down; // 把键盘鼠标的标志位合并。
#else
    uint32_t KeyMouse = (uint32_t)remoteData->ImgTmnLinkData.key.keyByte |
                        remoteData->ImgTmnLinkData.btnL << MOUSE_Left | remoteData->ImgTmnLinkData.btnR << MOUSE_Right |
                        remoteData->ImgTmnLinkData.btnM << MOUSE_MID | remoteData->ImgTmnLinkData.pause << KEY_PAUSE |
                        remoteData->ImgTmnLinkData.func << KEY_FUNC | remoteData->ImgTmnLinkData.rev << KEY_REV |
                        remoteData->ImgTmnLinkData.trigger << KEY_TRIGGER;

#endif

    for (int Index = 0; Index < KEYMOUSE_AMOUNT; Index++) // 遍历全部键位，更新他们的状态。
    {
        if (1 == (bool)(KeyMouse & (1 << Index))) // 判断第index位是否为1。
        {
            // 如果index位为1,说明为按下状态，开始计时。
            remoteData->KeyMouse.PressTime[Index]++;

            if (remoteData->KeyMouse.PressTime[Index] > TIME_KeyMouse_Press) // 满足按下的时间，视为按下
            {
                remoteData->KeyMouse.Press_Flag |= 1 << Index; // 设置该键的标志位为1
            }

            if (remoteData->KeyMouse.PressTime[Index] > TIME_KeyMouse_Press &&
                remoteData->KeyMouse.PressTime[Index] < TIME_KeyMouse_LongPress) // 长按判断
            {

                remoteData->KeyMouse.Short_Press_Flag |= 1 << Index; // 设置短按标志位
            }

            if (remoteData->KeyMouse.PressTime[Index] > TIME_KeyMouse_LongPress) // 长按判断
            {

                remoteData->KeyMouse.Long_Press_Flag |= 1 << Index; // 设置长按标志位
            }
        } else {
            // 如果index位为0,说明为松开状态，清空计时。

            if ((remoteData->KeyMouse.PressTime[Index] > TIME_KeyMouse_Press) &&
                (remoteData->KeyMouse.PressTime[Index] < TIME_KeyMouse_LongPress)) // 时间处于两者之间，为单击。
            {
                /*此时已按下，通过判断SWITCH标志位的状态来进行操作*/
                /*1.取SWITCH标志位*/
                uint32_t switchFlag = remoteData->KeyMouse.Switch_Flag & (1 << Index);

                /*2.如果SWITCH标志位已经存在（开）则清除（关闭）*/
                if (switchFlag == (1 << Index)) {
                    remoteData->KeyMouse.Switch_Flag &= ~(1 << Index);
                }

                else {
                    remoteData->KeyMouse.Switch_Flag |= 1 << Index;
                }

                remoteData->KeyMouse.Click_Flag |= 1 << Index; // 设置短按标志位
            }

            // 已经松开，将按下标志位置空。
            remoteData->KeyMouse.Press_Flag &= ~(1 << Index);
            remoteData->KeyMouse.Short_Press_Flag &= ~(1 << Index);
            remoteData->KeyMouse.Long_Press_Flag &= ~(1 << Index);

            remoteData->KeyMouse.PressTime[Index] = 0;
        }
    }
}



bool SetKeyMouseAction(uint8_t keyMouse, KeyAction_e Action) {
    switch (Action) {

        case KeyAction_PRESS: // 按下

            remote_handler.remote_UseData.KeyMouse.Press_Flag |= 1 << keyMouse;
            break;
        case KeyAction_SHORT_PRESS: // 短按
            remote_handler.remote_UseData.KeyMouse.Short_Press_Flag |= 1 << keyMouse;
            break;
        case KeyAction_LONG_PRESS: // 长按
            remote_handler.remote_UseData.KeyMouse.Long_Press_Flag |= 1 << keyMouse;
            break;
        case KeyAction_SWITCH: // 开关
            remote_handler.remote_UseData.KeyMouse.Switch_Flag |= 1 << keyMouse;
            ;
            break;
        case KeyAction_CLICK: // 开关
            remote_handler.remote_UseData.KeyMouse.Click_Flag |= 1 << keyMouse;

            break;
        default:
            break;
    }
    return 0;
}


bool CleanKeyMouseAction(uint8_t keyMouse, KeyAction_e Action) {
    switch (Action) {
        case KeyAction_PRESS: // 按下
            remote_handler.remote_UseData.KeyMouse.Press_Flag &= ~(1 << keyMouse);
            break;
        case KeyAction_SHORT_PRESS: // 短按
            remote_handler.remote_UseData.KeyMouse.Short_Press_Flag &= ~(1 << keyMouse);
            break;
        case KeyAction_LONG_PRESS: // 长按
            remote_handler.remote_UseData.KeyMouse.Long_Press_Flag &= ~(1 << keyMouse);
            break;
        case KeyAction_SWITCH: // 开关
            remote_handler.remote_UseData.KeyMouse.Switch_Flag &= ~(1 << keyMouse);
            break;
        case KeyAction_CLICK: // 点击
            remote_handler.remote_UseData.KeyMouse.Click_Flag &= ~(1 << keyMouse);

            break;
        default:
            break;
    }
    remote_handler.remote_UseData.KeyMouse.PressTime[keyMouse] = 0;
    return 0;
}

void CleanAllKeyMouseWitch(void) {
    for (int Index = 0; Index < KEYMOUSE_AMOUNT; Index++) // 遍历全部键位，更新他们的状态。
    {
        CleanKeyMouseAction(Index, KeyAction_SWITCH);
        remote_handler.remote_UseData.KeyMouse.PressTime[Index] = 0;
    }
}

/**
 * @brief  获取鼠标键盘某个键当前的动作
 * @param	键值  动作
 * @retval 返回键鼠动作状态  0 没有该动作 1 有该动作
 */
bool GetKeyMouseAction(uint8_t keyMouse, KeyAction_e Action) {
    uint8_t action = 0;
    switch (Action) {
        case KeyAction_PRESS: // 按下
            action = ((remote_handler.remote_UseData.KeyMouse.Press_Flag >> keyMouse) & 1);
            break;
        case KeyAction_SHORT_PRESS: // 短按

            action = ((remote_handler.remote_UseData.KeyMouse.Short_Press_Flag >> keyMouse) & 1);
            break;
        case KeyAction_LONG_PRESS: // 长按
            action = ((remote_handler.remote_UseData.KeyMouse.Long_Press_Flag >> keyMouse) & 1);
            break;
        case KeyAction_SWITCH: // 开关
            action = ((remote_handler.remote_UseData.KeyMouse.Switch_Flag >> keyMouse) & 1);
            break;
        case KeyAction_CLICK: { // 按下

            action = ((remote_handler.remote_UseData.KeyMouse.Click_Flag >> keyMouse) & 1);
            // 按下标志位只需要识别一次，为了防止识别到了点击后，标志位还存在，造成再次识别，故使用后清楚其标志位
            if (1 == action) {
                CleanKeyMouseAction(keyMouse, KeyAction_CLICK);
            }
            break;
        }
        default:
            action = 0;
            break;
    }
    return action;
}
bool GetPoleAction(uint8_t Pole_postion, uint8_t Pole_value) { return (Pole_postion == Pole_value) ? 1 : 0; }

void bsp_remote_handler_onlineCheck(void) {
    if (remote_handler.remote_check.InfoUpdateFrame < 1) {
        remote_handler.remote_check.OffLineFlag = 1;
    } else {
        remote_handler.remote_check.OffLineFlag = 0;
    }
    remote_handler.remote_check.InfoUpdateFrame = 0;
}

///*在线检测*/
uint8_t DR16_DataCheck(DR16_t* DR16) {
    if (DR16->rc.PoleLeft != RemotePole_UP && DR16->rc.PoleLeft != RemotePole_MID &&
        DR16->rc.PoleLeft != RemotePole_DOWN) /* 左拨杆 */
    {
        DR16->rc.PoleLeft = RemotePole_MID;
    }
    if (DR16->rc.PoleRight != RemotePole_UP && DR16->rc.PoleRight != RemotePole_MID &&
        DR16->rc.PoleRight != RemotePole_DOWN) /* 右拨杆 */
    {
        DR16->rc.PoleRight = RemotePole_DOWN;
    }
    if (DR16->rc.LeftX > 660 || DR16->rc.LeftX < -660) { /* 通道0 */
        DR16->rc.LeftX = 0;
    }
    if (DR16->rc.LeftY > 660 || DR16->rc.LeftY < -660) { /* 通道1 */
        DR16->rc.LeftY = 0;
    }
    if (DR16->rc.RightX > 660 || DR16->rc.RightX < -660) { /* 通道2 */

        DR16->rc.LeftY = 0;
    }
    if (DR16->rc.RightY > 660 || DR16->rc.RightY < -660) { /* 通道3 */
        DR16->rc.RightY = 0;
    }
    if (DR16->rc.Dial_Wheel > 660 || DR16->rc.Dial_Wheel < -660) { /* 波轮 */

        DR16->rc.Dial_Wheel = 0;
    }
    return 0;
}
#if REMOTE == DR16_EN
/**
 * @brief 根据云台命令更新DR16数据
 *
 * @param DR16
 * @param p_remoteCommand
 */
int8_t bsp_DR16_driver_updateFromGimbal(DR16_t* DR16, RemoteCommandTypeDef* p_remoteCommand) {

    DR16->rc.RightX                     = p_remoteCommand->cmdData.ch0 - RC_CH_VALUE_OFFSET;
    DR16->rc.RightY                     = p_remoteCommand->cmdData.ch1 - RC_CH_VALUE_OFFSET;
    DR16->rc.LeftX                      = p_remoteCommand->cmdData.ch2 - RC_CH_VALUE_OFFSET;
    DR16->rc.PoleRight                  = p_remoteCommand->cmdData.s1;
    DR16->rc.Dial_Wheel                 = p_remoteCommand->cmdData.ch4 - RC_CH_VALUE_OFFSET;
    DR16->keyBoard.Key_Code.press_W     = p_remoteCommand->cmdData.keyW;
    DR16->keyBoard.Key_Code.press_S     = p_remoteCommand->cmdData.keyS;
    DR16->keyBoard.Key_Code.press_A     = p_remoteCommand->cmdData.keyA;
    DR16->keyBoard.Key_Code.press_D     = p_remoteCommand->cmdData.keyD;
    DR16->keyBoard.Key_Code.press_Shift = p_remoteCommand->cmdData.keyShift;
    DR16->keyBoard.Key_Code.press_Z     = p_remoteCommand->cmdData.keyZ;
    DR16->keyBoard.Key_Code.press_C     = p_remoteCommand->cmdData.keyC;
    DR16->keyBoard.Key_Code.press_G     = p_remoteCommand->cmdData.keyG;
    DR16->keyBoard.Key_Code.press_V     = p_remoteCommand->cmdData.keyV;
    DR16->keyBoard.Key_Code.press_F     = p_remoteCommand->cmdData.keyF;
    DR16->keyBoard.Key_Code.press_B     = p_remoteCommand->cmdData.keyB;

    Remoter_deadband_limit(DR16);

    return 0;
}
#else

int8_t bsp_ImgTmnLink_driver_updateFromGimbal(ImgLinkCommand_t* ImgLinkData, RemoteCommandTypeDef* p_remoteCommand) {

    ImgLinkData->ctrlStickHrznR = p_remoteCommand->cmdData.ch0 - RC_CH_VALUE_OFFSET;
    ImgLinkData->ctrlStickVrtR  = p_remoteCommand->cmdData.ch1 - RC_CH_VALUE_OFFSET;
    ImgLinkData->ctrlStickHrznL = p_remoteCommand->cmdData.ch2 - RC_CH_VALUE_OFFSET;
    ImgLinkData->dial           = p_remoteCommand->cmdData.dial - RC_CH_VALUE_OFFSET;
    ImgLinkData->gear           = p_remoteCommand->cmdData.gear;

    ImgLinkData->key.keyBit.keyW     = p_remoteCommand->cmdData.keyW;
    ImgLinkData->key.keyBit.keyS     = p_remoteCommand->cmdData.keyS;
    ImgLinkData->key.keyBit.keyA     = p_remoteCommand->cmdData.keyA;
    ImgLinkData->key.keyBit.keyD     = p_remoteCommand->cmdData.keyD;
    ImgLinkData->key.keyBit.keyShift = p_remoteCommand->cmdData.keyShift;
    ImgLinkData->key.keyBit.keyZ     = p_remoteCommand->cmdData.keyZ;
    ImgLinkData->key.keyBit.keyC     = p_remoteCommand->cmdData.keyC;
    ImgLinkData->key.keyBit.keyG     = p_remoteCommand->cmdData.keyG;
    ImgLinkData->key.keyBit.keyR     = p_remoteCommand->cmdData.keyR;
    ImgLinkData->key.keyBit.keyE     = p_remoteCommand->cmdData.keyE;
    ImgLinkData->key.keyBit.keyB     = p_remoteCommand->cmdData.keyB;
    ImgLinkData->rev                 = p_remoteCommand->cmdData.KeyRev;
    ImgLinkData->pause               = p_remoteCommand->cmdData.KeyPause;
		ImgLinkData->key.keyBit.keyX	   = p_remoteCommand->cmdData.keyX;
    return 0;
}

#endif
