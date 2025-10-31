/******************************** Copyright (h)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_referee_driver.h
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
#ifndef __BSP_REFEREE_DRIVER_H
#define __BSP_REFEREE_DRIVER_H





/************************************头文件*******************************************/
#include "fifo.h"
#include "protocol.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>




/************************************宏定义*******************************************/
#define Referee_TX_BUF_NUM      128u
#define REFEREE_FIFO_BUF_LENGTH 2048u
#define Referee_RX_BUF_NUM      128u



/***********************************接口数据声明**************************************/

typedef uint8_t referee_rx_array_t[Referee_RX_BUF_NUM];

/*************************裁判系统回传******************************/

enum {
	  game_status_updateEvent = (0X01<< 0),  //1HZ
	  game_robot_hp_updateEvent=(0X01<< 1),  //3HZ
    robot_status_updateEvent = (0X01<< 2),  //10HZ
    power_heat_data_updateEvent = (0X01<< 3), // 50HZ
    hurt_data_updateEvent = (0X01<< 4),       //受伤后发送
    shoot_data_updateEvent = (0X01<< 5),       // 发子弹后发送
    bullet_remaining_updateEvent= (0X01<< 6), // 10HZ
		multi_communication_updateEvent= (0X01<< 7), // 30HZ
};

typedef enum {
    GAME_STATUS_CMD_ID         = 0x0001, 
    GAME_ROBOT_HP_CMD_ID       = 0x0003,
    ROBOT_STATE_CMD_ID         = 0x0201,
    POWER_HEAT_DATA_CMD_ID     = 0x0202,
    HURT_DATA_CMD_ID           = 0X0206,
    SHOOT_DATA_CMD_ID          = 0x0207,
    BULLET_REMAINING_CMD_ID    = 0x0208,
    MULTI_COMMUNICATION_CMD_ID = 0x0301
} referee_cmd_id_t;


// 比赛状态
typedef __packed struct // 0x0001
{
    uint8_t game_type     : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t SyncTimeStamp;
} game_status_t;


// 全场血量值
typedef __packed struct // 0x0003
{
    uint16_t red_1_robot_HP;
    uint16_t red_2_robot_HP;
    uint16_t red_3_robot_HP;
    uint16_t red_4_robot_HP;
    uint16_t red_5_robot_HP;
    uint16_t red_6_robot_HP;
    uint16_t red_7_robot_HP;
    uint16_t red_outpost_HP;
    uint16_t red_base_HP;
    uint16_t blue_1_robot_HP;
    uint16_t blue_2_robot_HP;
    uint16_t blue_3_robot_HP;
    uint16_t blue_4_robot_HP;
    uint16_t blue_5_robot_HP;
    uint16_t blue_6_robot_HP;
    uint16_t blue_7_robot_HP;
    uint16_t blue_outpost_HP;
    uint16_t blue_base_HP;
} game_robot_HP_t;


typedef __packed struct // 0x0201
{
    uint8_t robot_id;                       // 机器人ID
    uint8_t robot_level;                    // 机器人等级
    uint16_t current_HP;                    // 当前血量
    uint16_t maximum_HP;                    // 血量上限
    uint16_t shooter_barrel_cooling_value;  // 枪口每秒冷却值
    uint16_t shooter_barrel_heat_limit;     // 枪口热量上限
    uint16_t chassis_power_limit;           // 底盘功率上限
    uint8_t mains_power_gimbal_output  : 1; // 电源管理模块的输出情况
    uint8_t mains_power_chassis_output : 1;
    uint8_t mains_power_shooter_output : 1;
} robot_status_t;

typedef __packed struct // 0x0202
{
    uint16_t chassis_voltage; // 电源管理模块的chassis 口输出电压（单位：mV）
    uint16_t chassis_current; // 电源管理模块的chassis 口输出电流（单位：mA）
    float chassis_power;      // 底盘功率（单位：W）
    uint16_t buffer_energy;   // 缓冲能量（单位：J）
    uint16_t shooter_17mm_1_barrel_heat; // 第1 个17mm 发射机构的枪口热量
    uint16_t shooter_17mm_2_barrel_heat; // 第2 个17mm 发射机构的枪口热量
    uint16_t shooter_42mm_barrel_heat;   // 42mm 发射机构的枪口热量
} power_heat_data_t;

/**
  @brief 伤害状态：0x0206，受到伤害后发送
*/
typedef __packed struct {
    uint8_t armor_id            : 4; // 模块ID
    uint8_t HP_deduction_reason : 4; // 扣血原因
} hurt_data_t;

typedef __packed struct // 0x207
{
    uint8_t bullet_type;         // 弹丸类型
    uint8_t shooter_number;      // 发射机构ID
    uint8_t launching_frequency; // 弹丸射速（单位：Hz）
    float initial_speed;         // 弹丸初速度（单位：m/s）
} shoot_data_t;

typedef __packed struct // 208
{
    uint16_t projectile_allowance_17mm; // 17mm 弹丸允许发弹量
    uint16_t projectile_allowance_42mm; // 42mm 弹丸允许发弹量
    uint16_t remaining_gold_coin;       // 剩余金币数量
} projectile_allowance_t;

typedef __packed struct {
    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;
    uint16_t bulletRemaining;
} robot_interaction_data_t;

typedef struct {
    game_status_t game_status;
    game_robot_HP_t game_robot_HP;
    robot_status_t robot_status;
    power_heat_data_t power_heat_data;
    hurt_data_t hurt_data;
    shoot_data_t shoot_data;
    projectile_allowance_t projectile_allowance;
    robot_interaction_data_t robot_interaction_data;
    struct {
        uint16_t heroBullet;
        uint16_t uavBullet;
        uint16_t rudderBullet;
        uint16_t balanceBullet;
        uint16_t omniBullet;
        uint16_t selfBullet;
    } refereeFriendlyForceBulletRemaining;
    uint16_t cmdID;
    uint8_t Referee_OK;
} referee_RXMessage_t;

typedef struct {
    frame_header_struct_t referee_receive_header;
    unpack_data_t referee_unpack_obj;
    fifo_s_t referee_fifo;
    uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
} referee_RXfifo_t;

// Define the related functions about common USART driver
typedef struct {
    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
} bsp_referee_driver_usart_interface_t;

typedef struct {
    bsp_referee_driver_usart_interface_t usartInterface;
    int8_t (*pf_init)(void* p_container, int8_t (*pf_usart_init)(void),
                      int8_t (*pf_usart_deinit)(void));
    int8_t (*pf_deinit)(void*);
    uint32_t (*pf_read)(referee_RXMessage_t* referee_RXMessage);
    int (*pf_fifo_put)(referee_rx_array_t  refereeRxBuffer);
} bsp_referee_driver_t;



/***********************************接口函数声明**************************************/
extern int8_t bsp_referee_driver_init(void* p_container,

                                      int8_t (*pf_usart_init)(void),
                                      int8_t (*pf_usart_deinit)(void));

/*************************************************************************************/



#endif // __BSP_REFEREE_DRIVER_H
