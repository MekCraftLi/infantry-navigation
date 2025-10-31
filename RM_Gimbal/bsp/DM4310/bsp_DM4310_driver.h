/******************************** Copyright (h)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_M6020_driver.h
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
#ifndef __BSP_DM4310_DRIVER_H
#define __BSP_DM4310_DRIVER_H



/************************************头文件*******************************************/
#include "can.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>



/************************************宏定义*******************************************/

#define MIT_MODE      0x000
#define POS_MODE      0x100
#define SPD_MODE      0x200
#define PSI_MODE      0x300

#define DM4310_KP_MIN 0.0f
#define DM4310_KP_MAX 500.0f

#define DM4310_KD_MIN 0.0f
#define DM4310_KD_MAX 5.0f

typedef CAN_HandleTypeDef hcan_t;
/***********************************接口数据声明**************************************/

typedef enum { Motor1, Motor2, Motor3, Motor4, Motor5, Motor6, Motor7, Motor8, Motor9, Motor10, num } motor_num;

typedef enum { mit_mode = 1, pos_mode = 2, spd_mode = 3, psi_mode = 4 } mode_e;

// 电机参数
typedef struct {
    uint8_t read_flag;
    uint8_t write_flag;
    uint8_t save_flag;

    float UV_Value;   // 低压保护值
    float KT_Value;   // 扭矩系数
    float OT_Value;   // 过温保护值
    float OC_Value;   // 过流保护值
    float ACC;        // 加速度
    float DEC;        // 减速度
    float MAX_SPD;    // 最大速度
    uint32_t MST_ID;  // 反馈ID
    uint32_t ESC_ID;  // 接收ID
    uint32_t TIMEOUT; // 超时警报时间
    uint32_t cmode;   // 控制模式
    float Damp;       // 电机粘滞系数
    float Inertia;    // 电机转动惯量
    uint32_t hw_ver;  // 保留
    uint32_t sw_ver;  // 软件版本号
    uint32_t SN;      // 保留
    uint32_t NPP;     // 电机极对数
    float Rs;         // 电阻
    float Ls;         // 电感
    float Flux;       // 磁链
    float Gr;         // 齿轮减速比
    float PMAX;       // 位置映射范围
    float VMAX;       // 速度映射范围
    float TMAX;       // 扭矩映射范围
    float I_BW;       // 电流环控制带宽
    float KP_ASR;     // 速度环Kp
    float KI_ASR;     // 速度环Ki
    float KP_APR;     // 位置环Kp
    float KI_APR;     // 位置环Ki
    float OV_Value;   // 过压保护值
    float GREF;       // 齿轮力矩效率
    float Deta;       // 速度环阻尼系数
    float V_BW;       // 速度环滤波带宽
    float IQ_cl;      // 电流环增强系数
    float VL_cl;      // 速度环增强系数
    uint32_t can_br;  // CAN波特率代码
    uint32_t sub_ver; // 子版本号
    float u_off;      // u相偏置
    float v_off;      // v相偏置
    float k1;         // 补偿因子1
    float k2;         // 补偿因子2
    float m_off;      // 角度偏移
    float dir;        // 方向
    float p_m;        // 电机位置
    float x_out;      // 输出轴位置
} esc_inf_t;

// 电机回传信息结构体
typedef struct {
    int id;
    int state;
    int p_int;
    int v_int;
    int t_int;
    int kp_int;
    int kd_int;
    float pos;
    float vel;
    float tor;
    float Kp;
    float Kd;
    float Tmos;
    float Tcoil;
} motor_fbpara_t;

// 电机参数设置结构体
typedef struct {
    uint8_t mode;
    float pos_set;
    float vel_set;
    float tor_set;
    float cur_set;
    float kp_set;
    float kd_set;
} motor_ctrl_t;

typedef struct {
    uint8_t initSuc;
    uint16_t id;
    uint16_t mst_id;
    motor_fbpara_t para;
    motor_ctrl_t ctrl;
    esc_inf_t tmp;
    uint8_t writeSuc;
    uint8_t saveSuc;
} motor_t;

typedef union {
    float f_val;
    uint32_t u_val;
    uint8_t b_val[4];
} float_type_u;

// Define the related functions about common USART driver

typedef struct bsp_DM4310_driver {
    void (*pf_write)(hcan_t* hcan, motor_t* motor);
    void (*enable)(hcan_t*, uint16_t id, uint16_t MODE);
    void (*pf_read)(motor_t* motor, uint8_t* data);
    void (*pf_enquire)(uint16_t id);
    void (*pf_disable)(hcan_t*, uint16_t, uint16_t);
    void (*pf_MITwrite)(hcan_t* hcan, motor_t* motor, uint16_t motor_id, float pos, float vel, float kp, float kd,
                        float tor);
    void (*pf_cleanErr)(hcan_t* hcan, motor_t* motor);
    void (*pf_set_zero)(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id);
    void (*pfWriteReg)(uint16_t, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t);
    void (*pfPosSpdAndCurCtrl)(hcan_t* hcan, uint16_t motorID, float position, float speed, float current);
    void (*pfReadReg)(uint16_t, uint8_t);
    void (*pfSave)(uint16_t, uint8_t);
} bsp_DM4310_driver_t;

/***********************************接口函数声明**************************************/
int8_t bsp_DM4310_driver_init(bsp_DM4310_driver_t* p_container, motor_t*);


/*************************************************************************************/



#endif // __BSP_M6020_DRIVER_H
