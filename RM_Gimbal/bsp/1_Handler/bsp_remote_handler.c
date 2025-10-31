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
#define REMOTE_TASK_PRIO_RX osPriorityHigh // 优先级
#define REMOTE_STK_SIZE_RX 258                    // 任务堆栈大小

/***********************************数据声明******************************************/
static bsp_usart_driver_t remote_usartDriver;
// 遥控器数据接收数组
#if REMOTE == DR16_EN
static DR16_rx_array_t RemoteRxbuf[2];
static bsp_DR16_driver_t bsp_remote_driver;

#else
// 图传数据接收数组
static ImgLink_rx_array_t RemoteRxbuf[2];
static bsp_ImgTmnLink_driver_t bsp_remote_driver;
#endif

static uint32_t DWT_CNT_rxThread;


/***********************************函数声明******************************************/
static void Remote_rxThread(void* argument);

static int8_t bsp_usart_driver_send(uint8_t* pData);

int8_t bsp_remote_driver_usartInit(void);
int8_t bsp_remote_driver_usartDeInit(void);
int8_t bsp_remote_handler_init(void);
int8_t bsp_remote_handler_IRQHandler(void);


bool GetKeyMouseAction(uint8_t KeyMouse, KeyAction_e Action);
bool GetPoleAction(uint8_t Pole_postion, uint8_t Pole_value);
static void KeyMouseFlag_Update(remote_useData_t* remoteData);
bool CleanKeyMouseAction(uint8_t keyMouse, KeyAction_e Action);

uint8_t DR16_DataCheck(DR16_t* DR16);
void bsp_remote_handler_onlineCheck(void);
void bsp_remote_handler_CommandUpdate(RemoteCommandTypeDef* remoteCommand, DR16_t* DR16);
void CleanAllKeyMouseWitch(void);
bool SetKeyMouseAction(uint8_t keyMouse, KeyAction_e Action);
void bsp_remote_handler_CommandUpdateFromImgLink(RemoteCommandTypeDef* remoteCommand, ImgLinkCommand_t* ImgLinkData) ;

/***********************************全局变量******************************************/
bsp_remote_handler_t remote_handler = {
    .initFlag                  = false,
    .pf_init                   = bsp_remote_handler_init,
    .pf_getKeyMouseAction      = GetKeyMouseAction,
    .pf_setKeyMouseAction      = SetKeyMouseAction,
    .pf_cleanKeyMouseAction    = CleanKeyMouseAction,
    .pf_cleanAllKeyMouseAction = CleanAllKeyMouseWitch,
    .pf_getPoleAction          = GetPoleAction,
    .pf_check                  = bsp_remote_handler_onlineCheck,
};



/***********************************函数定义******************************************/
#if REMOTE == DR16_EN

int8_t bsp_remote_handler_init(void) 
{
    if (false != remote_handler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */


    /* 2,Init  queue                            */
    // 创建消息队列
    remote_handler.rxQueueHandle = xQueueCreate(1, sizeof(DR16_rx_array_t));

    // 创建更新队列
    remote_handler.SendQueueHandle = xQueueCreate(1, sizeof(remote_handler.remote_UseData.remoteCommand));

    if (!remote_handler.rxQueueHandle) {
        // can't create handler_queue


        return 0;
    }

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
 if (pdPASS != xTaskCreate((TaskFunction_t)Remote_rxThread, "remote_rxThreadhandle", REMOTE_STK_SIZE_RX,
                              &remote_handler, REMOTE_TASK_PRIO_RX, &remote_handler.rxThreadHandle)) {

        vQueueDelete(remote_handler.rxQueueHandle);

        return 0;
    }

    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
    bsp_usart_driver_init(&remote_usartDriver, bsp_usart_driver_send);
		
    // 5.2 bsp_DR16_drive
    bsp_DR16_driver_init(&bsp_remote_driver, bsp_remote_driver_usartInit, bsp_remote_driver_usartDeInit);
		
    remote_handler.initFlag = true;
    return 0;
}

static void Remote_rxThread(void* argument) 
{
   if (false == remote_handler.initFlag) {
        ;
    }
    BaseType_t xResult;
    DR16_rx_array_t remote_rxArray;

    while (1) {

        // 获取消息队列
        xResult = xQueueReceive(remote_handler.rxQueueHandle, &remote_rxArray,
                                portMAX_DELAY); // 挂起
        if (pdPASS == xResult) {
            // 对消息进行处理

            bsp_remote_driver.pf_read(remote_rxArray, &remote_handler.remote_UseData.DR16);
            DR16_DataCheck(&remote_handler.remote_UseData.DR16);
            KeyMouseFlag_Update(&remote_handler.remote_UseData);
            bsp_remote_handler_CommandUpdate(&remote_handler.remote_UseData.remoteCommand,
                                             &remote_handler.remote_UseData.DR16);
            xQueueOverwrite(remote_handler.SendQueueHandle, &remote_handler.remote_UseData.remoteCommand);

            // 帧率统计，数据更新标志位
            remote_handler.remote_check.InfoUpdateFrame++;
            remote_handler.remote_check.InfoUpdateFlag = 1;
            remote_handler.runTime_rxThread   = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
        }
    }
}

#else
int8_t bsp_remote_handler_init(void) {
    if (false != remote_handler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */


    /* 2,Init  queue                            */
    // 创建DR16遥控器和图传链路的消息队列
    remote_handler.rxQueueHandle = xQueueCreate(1, sizeof( ImgLink_rx_array_t));

    // 创建更新队列
    remote_handler.SendQueueHandle = xQueueCreate(1, sizeof(remote_handler.remote_UseData.remoteCommand));

    if (!remote_handler.rxQueueHandle) {
        // can't create handler_queue


        return 0;
    }

    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
		 if (pdPASS != xTaskCreate((TaskFunction_t)Remote_rxThread, "ImgLink_rxThread", REMOTE_STK_SIZE_RX,
                              &remote_handler, REMOTE_TASK_PRIO_RX, &remote_handler.rxThreadHandle)) {


        vQueueDelete(remote_handler.rxQueueHandle);

        return 0;
    }
   

    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive
    bsp_usart_driver_init(&remote_usartDriver, bsp_usart_driver_send);
    // 5.2 bsp_DR16_drive
    bsp_ImgTmnLink_driver_init(&bsp_remote_driver, bsp_remote_driver_usartInit, bsp_remote_driver_usartDeInit);
    // 5.3 bsp_imgTmnLink_drive
    remote_handler.initFlag = true;
    return 0;
}


static void Remote_rxThread(void* argument) {
	  while(false == remote_handler.initFlag){;}
	
    BaseType_t xResult;
    ImgLink_rx_array_t remote_rxArray;

    while (1) {

        // 获取消息队列通道2
        xResult = xQueueReceive(remote_handler.rxQueueHandle, &remote_rxArray,
                                portMAX_DELAY); // 挂起

        if (pdPASS == xResult) {
            // 对消息进行处理

            bsp_remote_driver.pf_read(remote_rxArray, &remote_handler.remote_UseData.ImgTmnLinkData);

            KeyMouseFlag_Update(&remote_handler.remote_UseData);
					
            bsp_remote_handler_CommandUpdateFromImgLink(&remote_handler.remote_UseData.remoteCommand,
			      &remote_handler.remote_UseData.ImgTmnLinkData);
		      	xQueueOverwrite(remote_handler.SendQueueHandle, &remote_handler.remote_UseData.remoteCommand);

            // 帧率统计，数据更新标志位
            remote_handler.remote_check.InfoUpdateFrame++;
            remote_handler.remote_check.InfoUpdateFlag = 1;

            remote_handler.runTime_rxThread = DWT_GetDeltaT((void*)&DWT_CNT_rxThread);
        }
    }
}
#endif

void remoteValueTokeyMouseFlag(int16_t remoteValue, int16_t remoteUpValue, int16_t remoteDownValue, uint8_t* upFlag,
                               uint8_t* downFlag) 
{
    if (remoteValue > remoteUpValue) {
        *upFlag   = 1;
        *downFlag = 0;
    }

    else if (remoteValue < remoteDownValue) {
        *upFlag   = 0;
        *downFlag = 1;
    }

    else {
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
static void KeyMouseFlag_Update(remote_useData_t* remoteData)
{

#if REMOTE == DR16_EN
	  uint8_t dialWheelUp   = 0;
    uint8_t dialWheelDown = 0;
    uint8_t polelLeftUp   = GetPoleAction(remoteData->DR16.rc.PoleLeft, RemotePole_UP);
    uint8_t polelLeftDown = GetPoleAction(remoteData->DR16.rc.PoleLeft, RemotePole_DOWN);
    remoteValueTokeyMouseFlag(remoteData->DR16.rc.Dial_Wheel, 200, -200, &dialWheelUp, &dialWheelDown);

    uint32_t KeyMouse = (uint32_t)remoteData->DR16.keyBoard.key_code | remoteData->DR16.mouse.keyLeft << MOUSE_Left |
                        remoteData->DR16.mouse.keyRight << MOUSE_Right | dialWheelUp << DialWheel_Up |
                        dialWheelDown << DialWheel_Down | polelLeftUp << poleLeft_Up |
                        polelLeftDown << poleLeft_Down; // 把键盘鼠标的标志位合并。
#else
    uint32_t KeyMouse =
        (uint32_t)remoteData->ImgTmnLinkData.key.keyByte | remoteData->ImgTmnLinkData.btnL << MOUSE_Left |
        remoteData->ImgTmnLinkData.btnR << MOUSE_Right | remoteData->ImgTmnLinkData.btnM << MOUSE_MID |
        remoteData->ImgTmnLinkData.pause << KEY_PAUSE | remoteData->ImgTmnLinkData.func << KEY_FUNC |
        remoteData->ImgTmnLinkData.rev << KEY_REV | remoteData->ImgTmnLinkData.trigger << KEY_TRIGGER;
	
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

int8_t bsp_usart_driver_send(uint8_t* pData) {
    if (remote_handler.initFlag == false) {

        // 打印

        return 0;
    }

	 if (remote_handler.rxThreadHandle != NULL) {

        if (pdPASS != xQueueOverwriteFromISR(remote_handler.rxQueueHandle, (void*)pData, 0)) {

            return 0;
        }
    }	

    return 1;
}

// 1.遥控器驱动串口初始化
int8_t bsp_remote_driver_usartInit(void) {
	 #if REMOTE == DR16_EN
    remote_usartDriver.pf_readFullDoubleInit(REMOTE_HUART, RemoteRxbuf[0], RemoteRxbuf[1], DR16_RX_BUF_NUM);
	#else
	  remote_usartDriver.pf_readFullDoubleInit(REMOTE_HUART, RemoteRxbuf[0], RemoteRxbuf[1], ImgLink_RX_BUF_NUM);
#endif
    return 0;
}

// 2.遥控器回调函数
int8_t bsp_remote_handler_IRQHandler(void) {
		 #if REMOTE == DR16_EN
    remote_usartDriver.pf_fulldoubleIRQHandler(&remote_usartDriver, REMOTE_HUART, RemoteRxbuf[0], RemoteRxbuf[1],
                                               DR16_RX_BUF_NUM, Remote_RXMessLen);
	#else
   remote_usartDriver.pf_fulldoubleIRQHandler(&remote_usartDriver, REMOTE_HUART, RemoteRxbuf[0], RemoteRxbuf[1],
                                              ImgLink_RX_BUF_NUM, ImgLink_RxMessLen); 
#endif	
	return 0;
}

// 3.遥控器Deinit
int8_t bsp_remote_driver_usartDeInit(void) { return 0; }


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

        case KeyAction_CLICK: // 按下
        {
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
    }

    else {
        remote_handler.remote_check.OffLineFlag = 0;
    }

    remote_handler.remote_check.InfoUpdateFrame = 0;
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
/*在线检测*/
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

    if (DR16->rc.LeftX > 660 || DR16->rc.LeftX < -660) /* 通道0 */
    {
        DR16->rc.LeftX = 0;
    }

    if (DR16->rc.LeftY > 660 || DR16->rc.LeftY < -660) /* 通道1 */
    {
        DR16->rc.LeftY = 0;
    }

    if (DR16->rc.RightX > 660 || DR16->rc.RightX < -660) /* 通道2 */
    {

        DR16->rc.LeftY = 0;
    }

    if (DR16->rc.RightY > 660 || DR16->rc.RightY < -660) /* 通道3 */
    {
        DR16->rc.RightY = 0;
    }

    if (DR16->rc.Dial_Wheel > 660 || DR16->rc.Dial_Wheel < -660) /* 波轮 */
    {

        DR16->rc.Dial_Wheel = 0;
    }

    return 0;
}

#if REMOTE == DR16_EN
void bsp_remote_handler_CommandUpdate(RemoteCommandTypeDef* remoteCommand, DR16_t* DR16) {

    remoteCommand->cmdData.ch0      = DR16->rc.ch0;
    remoteCommand->cmdData.ch1      = DR16->rc.ch1;
    remoteCommand->cmdData.ch2      = DR16->rc.ch2;
    remoteCommand->cmdData.ch4      = DR16->rc.ch4;
    remoteCommand->cmdData.s1       = DR16->rc.PoleRight;
    remoteCommand->cmdData.keyA     = DR16->keyBoard.Key_Code.press_A;
    remoteCommand->cmdData.keyW     = DR16->keyBoard.Key_Code.press_W;
    remoteCommand->cmdData.keyC     = DR16->keyBoard.Key_Code.press_C;
    remoteCommand->cmdData.keyD     = DR16->keyBoard.Key_Code.press_D;
    remoteCommand->cmdData.keyS     = DR16->keyBoard.Key_Code.press_S;
    remoteCommand->cmdData.keyZ     = DR16->keyBoard.Key_Code.press_Z;
    remoteCommand->cmdData.keyF     = DR16->keyBoard.Key_Code.press_F;
    remoteCommand->cmdData.keyV     = DR16->keyBoard.Key_Code.press_V;
    remoteCommand->cmdData.keyG     = DR16->keyBoard.Key_Code.press_G;
    remoteCommand->cmdData.keyB     = DR16->keyBoard.Key_Code.press_B;
}
#else
void bsp_remote_handler_CommandUpdateFromImgLink(RemoteCommandTypeDef* remoteCommand, ImgLinkCommand_t* ImgLinkData) {

    remoteCommand->cmdData.ch0 = ImgLinkData->ctrlStickHrznR + 1024;
    remoteCommand->cmdData.ch1 = ImgLinkData->ctrlStickVrtR + 1024;
    remoteCommand->cmdData.ch2 = ImgLinkData->ctrlStickHrznL + 1024;
    remoteCommand->cmdData.dial = ImgLinkData->dial + 1024;

    remoteCommand->cmdData.gear = ImgLinkData->gear;

    remoteCommand->cmdData.keyA     = ImgLinkData->key.keyBit.keyA;
    remoteCommand->cmdData.keyW     = ImgLinkData->key.keyBit.keyW;
    remoteCommand->cmdData.keyC     = ImgLinkData->key.keyBit.keyC;
    remoteCommand->cmdData.keyD     = ImgLinkData->key.keyBit.keyD;
    remoteCommand->cmdData.keyS     = ImgLinkData->key.keyBit.keyS;
	remoteCommand->cmdData.keyShift = ImgLinkData->key.keyBit.keyShift;
    remoteCommand->cmdData.keyZ        = ImgLinkData->key.keyBit.keyZ;
    remoteCommand->cmdData.keyE        = ImgLinkData->key.keyBit.keyE;
    remoteCommand->cmdData.keyR        = ImgLinkData->key.keyBit.keyR;
    remoteCommand->cmdData.keyG        = ImgLinkData->key.keyBit.keyG;
    remoteCommand->cmdData.keyB        = ImgLinkData->key.keyBit.keyB;
	  remoteCommand->cmdData.keyX        = ImgLinkData->key.keyBit.keyX;
	  remoteCommand->cmdData.KeyRev  = ImgLinkData->rev;
    remoteCommand->cmdData.KeyPause    = ImgLinkData->pause;
	
}
#endif


