/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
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
#include "1_Handler/bsp_cap_handler.h"
#include "1_Handler/bsp_referee_handler.h"
#include "1_Handler/bsp_remote_handler.h"
#include "1_Handler/bsp_error_handler.h"
#include "Task_send.h"
#include "bsp_dwt.h"
#include "chassis_handler.h"
#include "init.h"

/************************************宏定义*******************************************/

/***********************************数据声明******************************************/
uint32_t DWT_CNT_updateTime_1;
uint32_t DWT_CNT_updateTime_2;
struct Send_userData_s {
    // 任务运行的时间
    float runTime_sendTask;
    float power_heat_data_updateTime;
		float shoot_data_updateTime;
    uint8_t pc_state;
    uint8_t pc_enFlag;
} send_userData;
/***********************************函数声明******************************************/
static void cap_sendData(void);
static void can_sendShoot(void);
static void can_sendFireSpeed(void);

/***********************************全局变量******************************************/

/***********************************函数定义******************************************/

void sendTask(void const* argument) {
    EventBits_t eventBits;
    osDelay(1000);
  while (1) {
	  if(referee_handler.updateEventGroupHandle != NULL){
			  eventBits = xEventGroupWaitBits(referee_handler.updateEventGroupHandle, power_heat_data_updateEvent | shoot_data_updateEvent,
									    	 pdTRUE, pdFALSE	,pdMS_TO_TICKS(20));
			
        if (referee_handler.RXMessage.Referee_OK == 1) {
            if ((eventBits & (power_heat_data_updateEvent)) != 0) {

                cap_sendData(); // 主要更新缓冲 power_heat_data.buffer_energy
                can_sendShoot(); //主要更新发射热量 power_heat_data.shooter_17mm_1_barrel_heat
	    		send_userData.power_heat_data_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_updateTime_1);
         }
            if ((eventBits  & (shoot_data_updateEvent)) != 0) {
                can_sendFireSpeed(); //shoot_data.initial_speed
							send_userData.shoot_data_updateTime = DWT_GetDeltaT((void*)&DWT_CNT_updateTime_2);
          }
	}else if(referee_handler.referee_check.OffLineFlag == 1){
					//裁判系统掉线,而电容还存在的情况
						cap_sendData();
			}
   }else{
			osDelay(10000);
		}
	}
}

static void cap_sendData(void) {
 		//C板上电后需要先给电容发值，电容才会回传值。
		//上电后，检查任务比发送任务后运行，故先给电容发送值之后才运行检测任务，从而电容在线
		//如果C板不掉电，电容重启，不给电容发则会导致电容一直不回传消息，处于离线状态
		//如果一直给电容发则会造成上电时序问题，导致电容通讯有问题
	if (cap_handler.cap_check.OffLineFlag == 1 ) {
//		if( referee_handler.RXMessage.robot_status.mains_power_chassis_output == 0){
//					//电容没启动
//			return ;
//		}else{
//			//电容启动过程中或者电容坏
//			osDelay(3000);
//		}
		return ;
	}
	  static const __packed functionFlag_t* const functionFlag =&chassisHandler.chassisData.functionFlag;
	  const uint16_t buffer_energy_limit = BUFFER_ENERGY_LIMIT;
	  uint8_t cap_killFlag = 0;
	 float chassis_power = 0;
	 static const __packed uint16_t* const  power_limit  =	&referee_handler.RXMessage.robot_status.chassis_power_limit;
    static const __packed uint16_t* const power_buffer = &referee_handler.RXMessage.power_heat_data.buffer_energy;

    cap_handler.pf_write(chassis_power, *power_limit,
                         *power_buffer,buffer_energy_limit, functionFlag->capFlag.capEnFlag,
                         cap_killFlag,  functionFlag->capFlag.capSuperFlag);
}

static void can_sendShoot(void) {
	        /* 云台通信 */
	  uint8_t shootEnFlag = 1;
	  uint8_t small_big_FU = 0;
		if(referee_handler.RXMessage.projectile_allowance.projectile_allowance_17mm >= 2 && referee_handler.RXMessage.game_status.game_progress == 4)
		{
						shootEnFlag = 1;
		}else{
						shootEnFlag = 0;		
		}
		
		if(referee_handler.RXMessage.game_status.stage_remain_time < 4 * 60) {
			small_big_FU = 1;//大符
		} else {
			small_big_FU = 0; //小符
		}
		
    bsp_can_handler_CAN2_SendShoot(referee_handler.RXMessage.robot_status.shooter_barrel_heat_limit, 
																	referee_handler.RXMessage.power_heat_data.shooter_17mm_1_barrel_heat,
																	referee_handler.RXMessage.robot_status.shooter_barrel_cooling_value,
																	small_big_FU,shootEnFlag,
																	referee_handler.RXMessage.robot_status.robot_id);
}

static void can_sendFireSpeed(void) { 
	bsp_can_handler_CAN2_SendFireSpeed(referee_handler.RXMessage.shoot_data.initial_speed,referee_handler.RXMessage.shoot_data.launching_frequency); 
}

