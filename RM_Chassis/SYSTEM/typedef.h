#ifndef __TYPEDEFS_H
#define __TYPEDEFS_H

#include "stm32f4xx_hal.h"
#include "can.h"
#include "usart.h"
#include "spi.h"
#include <stdint.h>
#include "cmsis_os.h"
#include "arm_math.h"
#pragma anon_unions

/*************CAN对外数据接口************/
typedef struct
{
    CAN_HandleTypeDef *Canx;
    CAN_RxHeaderTypeDef CAN_RxHeader;
    uint8_t CANx_Export_RxMessage[8];
} Can_Export_Data_t;

/*************CAN发送数据接口************/
typedef struct
{
    CAN_HandleTypeDef *Canx;
    CAN_TxHeaderTypeDef CAN_TxHeader;
    uint8_t CANx_Send_TxMessage[8];
} Can_Send_Data_t;
/*************串口发送数据接口************/
#define USART_TX_BUF_NUM 32u
typedef struct
{
    UART_HandleTypeDef *huartx;
	uint8_t  TxMessage_Len;
	uint8_t USART_Send_TxMessage[USART_TX_BUF_NUM];
} USART_Send_Data_t;
/*************串口接收数据接口************/
#define Referee_RX_BUF_NUM 64u
typedef struct
{
  uint8_t Referee_RxMessage[Referee_RX_BUF_NUM];  
} Referee_RXQueue_t;
#define REMOTE_RX_BUF_NUM 36u



typedef struct
{
   	uint8_t Remote_RxMessage[REMOTE_RX_BUF_NUM];  
} Remote_RXQueue_t;
#define CAP_RX_BUF_NUM 18u
typedef struct
{
   	uint8_t Cap_RxMessage[CAP_RX_BUF_NUM];  
} Cap_RXQueue_t;
/*************SPI发送数据接口************/
#define SPI_TX_BUF_NUM  4u
typedef struct
{
    SPI_HandleTypeDef *hspi;
	  uint8_t  TxMessage_Len;
	  uint8_t SPI_TxMessage[SPI_TX_BUF_NUM];
} SPI_TX_Data_t;
/*************SPI接收数据接口************/
#define SPI_RX_BUF_NUM  16u
typedef struct
{
    SPI_HandleTypeDef *hspi;
   	uint8_t SPI_RxMessage[SPI_RX_BUF_NUM];  
} SPI_RX_Data_t;

/**********陀螺仪对外数据接口************/
typedef struct
{
    struct
    {
        float x; //浮点数pitch轴的方向向量
        float y; //浮点数Y轴方向向量
        float z; //浮点数yaw轴的转动速度
    } Finally_Gyro;
    struct
    {
        float Roll;  //ROLL轴方向，当前的角度值
        float Pitch; //PITCH轴方向
        float Yaw;   //YAW轴方向
    } Finally_Eular;

    float Finally_totalPitch;
    float Target_pitch; //开机定义值
    uint8_t OffLineFlag;
    uint32_t IMUExport_FPS;
} GY_IMUExport_t;

/**********系统时间对外数据接口************/
typedef struct
{
    uint32_t WorldTime;      //世界时间
    uint32_t Last_WorldTime; //上一次世界时间
} WorldTime_RxTypedef;
void Get_FPS(WorldTime_RxTypedef *time, uint32_t *FPS);

/************临时全局访问变量***************/
extern uint32_t Robot_FPS;
extern uint32_t GetData_FPS;
extern uint8_t RoboInit_Complete;


typedef struct
	{
	uint8_t  cap_error_flag;      //错误标志
  uint8_t  cap_min_flag; //电容低电压标志、不放电
	uint8_t  cap_max_flag;  //电容达到最大负载电流
	uint8_t  cap_kill_flag;
	uint8_t  cap_en_flag;
	}Cap_flag_t;
typedef struct
{
    uint8_t fire_flag ;
    uint8_t block_flag ;
    uint8_t pc_flag;
}gimbal_flag_t;
typedef struct
{
    uint8_t gyro_flag ;
}chassis_flag_t;
typedef struct
{
	chassis_flag_t chassis_flag;
	gimbal_flag_t gimbal_flag;
	Cap_flag_t Cap_flag;
}Infantry_Flag_t;

extern Infantry_Flag_t infantry_flag;
extern osMessageQId CAN_RXHandle;
extern osMessageQId CAN_TXHandle;
extern osMessageQId USART_TXHandle;
extern osMessageQId SPI_TXHandle;
extern osMessageQId SPI_RXHandle;
extern osMessageQId Remote_RXHandle;
extern osMessageQId Referee_RXHandle;
extern osMessageQId Cap_RXHandle;

extern osThreadId Task_commHandle;
#endif /* __TYPEDEFS_H */
