/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               Task_send.c
** @author:
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/



/************************************头文件*******************************************/
#include "1_Handler/bsp_can_handler.h"
#include "1_Handler/bsp_pc_handler.h"
#include "1_Handler/bsp_remote_handler.h"
#include "Task_send.h"
#include "bsp_dwt.h"
#include "gimbal_handler.h"


/************************************宏定义*******************************************/
#define PC_AIMFU_ENABLE 0
#define PC_AIMFU_SMALL  1
#define PC_AIMFU_BIG    2

#define SPEED_FIX 1.05f
/***********************************数据声明******************************************/
struct Send_userData_s {

    float runTime_sendTask;
    float runTime_freTask;
    PCState_e pc_state;
    uint8_t pc_enFlag;
	uint8_t stopLog;
	uint8_t signTestFlag;
	uint8_t signTimeStatus;
} send_userData;
static uint32_t DWT_CNT_FreTask;
static uint32_t DWT_CNT_sendTask;
/***********************************函数声明******************************************/
void plotHorizonPoint(float x, float y, float z, float* resultX, float* resultY);

/***********************************全局变量******************************************/
static void pc_sendData(void);

/***********************************函数定义******************************************/
void sendTask(void const* argument) {

    vTaskDelay(200);
    BaseType_t xResult;
    uint8_t remoteData[8];
    while (1) {
        xResult = xQueueReceive(remote_handler.SendQueueHandle, remoteData, portMAX_DELAY);
        if (xResult == pdPASS) {
            bsp_can_handler_CAN2_SendRemoteData(remoteData);
			 osDelay(7);
			 bsp_can_handler_CAN2_SendRemoteData(remoteData);
            send_userData.runTime_sendTask = DWT_GetDeltaT((void*)&DWT_CNT_sendTask);
        }

    }
}

void FreTask(void const* argument) {
    vTaskDelay(5000);
	uint32_t sendTime = 0;
    while (1) {
		sendTime ++;
        pc_sendData();
		if(sendTime % 10 == 0){
			
#ifdef DEBUG_MODE
			
		bspCanSendMotionCommand(
			gimbalHandler.gimbalData.pcData_interface.vx,
			gimbalHandler.gimbalData.pcData_interface.vy,
			gimbalHandler.gimbalData.pcData_interface.wz
			);
#endif
			
#if 1
        bsp_can_handler_CAN2_SendFlag(
            gimbalHandler.gimbalData.remoteData_interface.turnFlag, pc_handler.pc_txMess.tx_data.PC_state,
            gimbalHandler.shootData.controlData.StateMachine.current_state, imu_handler.imuData.roll_Angle,
#ifndef DEBUG_MODE			
            gimbalHandler.gimbalData.pcData_interface.identifyFlag, 
#else
			0,
#endif
			pc_handler.pc_check.OffLineFlag,
            can_handler.g_check->OffLineFlag, can_handler.g_CyberGear.OffLineFlag, can_handler.g_M6020.OffLineFlag);
		}
#elif 1
        bsp_can_handler_CAN2_SendFlag(
            gimbalHandler.gimbalData.remoteData_interface.turnFlag, pc_handler.pc_txMess.tx_data.PC_state,
            gimbalHandler.shootData.controlData.StateMachine.current_state, imu_handler.imuData.roll_Angle,
            gimbalHandler.gimbalData.pcData_interface.identifyFlag, pc_handler.pc_check.OffLineFlag,
            can_handler.g_check->OffLineFlag, can_handler.g_CyberGear.OffLineFlag, can_handler.g_M6020.OffLineFlag);
		}
#endif
		
		
        send_userData.runTime_freTask = DWT_GetDeltaT((void*)&DWT_CNT_FreTask);
        osDelay(2);
    }
}
/**
 *@brief PC数据发送
 *
 */
#if GIMBAL == OMNI_GIMBAL_NEO
uint8_t bulletTime = 20
; // 85
#else
uint8_t bulletTime = 75; // 85
#endif 
void pc_sendData(void) {
    const KeyList_e remote_mouse_Right     = MOUSE_Right;
    const KeyList_e remote_mouse_Mid       = MOUSE_MID;
	const KeyList_e remote_Key_Ctrl        = KEY_CTRL;
    KeyAction_e remote_mouseAction_PRESS   = KeyAction_PRESS;

    const gimbal_mode_e* const gimbalMode  = &gimbalHandler.gimbalData.gimbalMode;
    const float* const p_pc_realYawAngle   = &gimbalHandler.gimbalData.controlData.realYawAngle;
    const float* const p_pc_realPitchAngle = &gimbalHandler.gimbalData.controlData.realPitchAngle;
    const uint8_t* const p_pc_enemyColor   = &can_handler.g_referee_rxMessage.color_flag;
	  const float* const p_speed               = &gimbalHandler.gimbalData.chassisData_interface.speed;
	  const float* const p_direction           = &gimbalHandler.gimbalData.chassisData_interface.direction;
	
#ifndef DEBUG_MODE
	uint8_t* pcTestFlag                    = &pc_handler.pc_rxMess.rx_data.accuray;

	uint8_t signTimeStatus                = can_handler.g_referee_rxMessage.big_small_FU;

    /*自瞄状态*/
    if (remote_handler.pf_getKeyMouseAction(remote_mouse_Mid, remote_mouseAction_PRESS)) {

            send_userData.pc_state = (PCState_e)((uint8_t)smallFuState + signTimeStatus); // 大小符

    } else if (remote_handler.pf_getKeyMouseAction(remote_mouse_Right, remote_mouseAction_PRESS)) {
        // 没按下鼠标中键
		// 改动：按住Ctrl打符
		if (remote_handler.pf_getKeyMouseAction(remote_Key_Ctrl, remote_mouseAction_PRESS) ){
			send_userData.pc_state = smallFuState;
		} else {
			send_userData.pc_state = carState; // 打击装甲板
		}
	}else{
		send_userData.pc_state = carState; // 打击装甲板
	}
	
	if(gimbalHandler.gimbalData.pcData_interface.identifyFlag == 1) {
		send_userData.stopLog |= 1;
	}
        
    /*自瞄模式使能*/
    if (*gimbalMode == GIMBAL_MODE_PC) {
        send_userData.pc_enFlag = 1;
    } else {
        send_userData.pc_enFlag = 0;
    }
	
	if (*pcTestFlag & 0x01) {
		send_userData.pc_state = smallFuState;
	} else if (*pcTestFlag & 0x01 << 1) {
		send_userData.pc_state = bigFuState;
	}

    bsp_pc_handler_send(*p_pc_realYawAngle, *p_pc_realPitchAngle, send_userData.pc_state, send_userData.pc_enFlag,
                        *p_pc_enemyColor, gimbalHandler.shootData.controlData.functionFlag.SingleBulletDelay, send_userData.stopLog, *p_speed * SPEED_FIX , *p_direction + *p_pc_realYawAngle);
						
#endif
}
