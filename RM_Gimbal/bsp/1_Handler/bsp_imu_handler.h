/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "BMI088/bsp_BMI088_driver.h"
#include "QuaternionEKF.h"
#include "Freertos.h"
#include "queue.h"
#include "task.h"
#include "semphr.h"
#include "cmsis_os.h"
#define BMI088_MODE 0 //为1时启动校准

#define X 0
#define Y 1
#define Z 2

#define INS_TASK_PERIOD 1
#define ANGLE_TO_RAD 57.295779513f   //180/PI
#define INS_YAW_ADDRESS_OFFSET    0
#define INS_PITCH_ADDRESS_OFFSET  1
#define INS_ROLL_ADDRESS_OFFSET   2
#define INS_GYRO_X_ADDRESS_OFFSET 0
#define INS_GYRO_Y_ADDRESS_OFFSET 1
#define INS_GYRO_Z_ADDRESS_OFFSET 2
#define INS_ACCEL_X_ADDRESS_OFFSET 0
#define INS_ACCEL_Y_ADDRESS_OFFSET 1
#define INS_ACCEL_Z_ADDRESS_OFFSET 2
#define INS_MAG_X_ADDRESS_OFFSET 0
#define INS_MAG_Y_ADDRESS_OFFSET 1
#define INS_MAG_Z_ADDRESS_OFFSET 2

typedef struct
{
    float q[4]; // 四元数估计值

    float Gyro[3];
    float Accel[3];
	  float Angle[3];
    float MotionAccel_b[3];
    float MotionAccel_n[3];

    float AccelLPF;

    float xn[3];
    float yn[3];
    float zn[3];

    float atanxz;
    float atanyz;

    float Roll;
    float Pitch;
    float Yaw;
    float YawTotalAngle;
	 
} INS_t;

typedef struct
{
    uint8_t flag;

    float scale[3];

    float Yaw;
    float Pitch;
    float Roll;
} IMU_Param_t;

extern INS_t INS;


typedef struct{
    
    float Yaw_Speed;
    float Pitch_Speed; 
    float  roll_Speed; 
    float Yaw_Angle;
    float Pitch_Angle;
	  float roll_Angle;
}imu_data_t;

typedef struct {
    uint8_t InfoUpdateFlag;   // 信息读取更新标志
    uint16_t InfoUpdateFrame; // 帧率
    uint8_t OffLineFlag;      // 设备离线标志
} imu_check_t;

typedef struct
{
     //线程是否初始化的标志位
    uint8_t   initFlag;
    //任务运行的时间
    imu_data_t imuData;
    float runTime_Thread;
    //用到的全局变量
     imu_check_t  check;

    //所用消息队列

    //任务句柄

    TaskHandle_t   ThreadHandle;
    //子线程的任务句柄
    
} bsp_imu_handler_t;
extern bsp_imu_handler_t imu_handler;
extern int8_t bsp_imu_handler_init(void);
extern void bsp_imu_handler_onlineCheck(void)	;
#endif
