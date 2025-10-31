/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_M6020_driver.c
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
#include "bsp_DJIMotor_driver.h"
#include "init.h"



/************************************宏定义*******************************************/




/***********************************数据声明******************************************/



/***********************************函数声明******************************************/



/***********************************全局变量******************************************/



/***********************************函数定义******************************************/





/*******************************用户数据定义************************************/

/***********************************接口赋值************************************/
#define PI 3.14159265358979f
/*******************************************************************************/

int8_t bsp_DJIMotor_driver_write(struct bsp_DJIMotor_driver_t* p_container,
                                 void* hcan,
                                 uint32_t id_type, uint32_t id,
                                 int16_t M1_data, int16_t M2_data,
                                 int16_t M3_data, int16_t M4_data)
{

    bsp_DJIMotor_driver_t* p_DJIMotorDriver = p_container;
    uint8_t DJIMotors_current[8];
    DJIMotors_current[0] = (M1_data >> 8);
    DJIMotors_current[1] = M1_data;
    DJIMotors_current[2] = (M2_data >> 8);
    DJIMotors_current[3] = M2_data;
    DJIMotors_current[4] = (M3_data >> 8);
    DJIMotors_current[5] = M3_data;
    DJIMotors_current[6] = (M4_data >> 8);
    DJIMotors_current[7] = M4_data;

    p_DJIMotorDriver->p_canDriverInterface.pf_write(hcan, id_type, id,
                                          DJIMotors_current);
    return 0;
}

int8_t bsp_DJIMotor_driver_read(uint8_t* DJIMotorRxBuffer,
                                DJIMotors_measure_t* DJIMotor_measure,
                                float  DJIMotors_ratio, uint8_t AngleEnableFlag)
{
    DJIMotor_measure->last_ecd = DJIMotor_measure->ecd;
    DJIMotor_measure->ecd = (uint16_t)(DJIMotorRxBuffer[0] << 8 |
                                       DJIMotorRxBuffer[1]);
    DJIMotor_measure->speed_rpm = (int16_t)(DJIMotorRxBuffer[2] << 8 |
                                            DJIMotorRxBuffer[3]);
    DJIMotor_measure->current = (int16_t)(DJIMotorRxBuffer[4] << 8 |
                                          DJIMotorRxBuffer[5]);
    DJIMotor_measure->temperate = DJIMotorRxBuffer[6];

    DJIMotor_measure->speedRadianS = DJIMotors_RPM_TO_RAD / DJIMotors_ratio*
                                     DJIMotor_measure->speed_rpm;

    //因为部分电机控制不需要计算角度，故标志位为零时，不使能角度计算
		//3508编码器差值计算角度
    if (1 == AngleEnableFlag)
    {
        //转子转了多少圈
        static  float Angle_per = 0;

        if (DJIMotor_measure->ecd - DJIMotor_measure->last_ecd < -
                DJIMotors_HALF_ECD_RANGE) //具体参数可以计算一下
        {
            Angle_per += 2 * PI / DJIMotors_ratio;
        }

        if (DJIMotor_measure->ecd - DJIMotor_measure->last_ecd >
                DJIMotors_HALF_ECD_RANGE)
        {
            Angle_per -= 2 * PI / DJIMotors_ratio;
        }

        //保证在-PI到PI之间
        if (Angle_per >= PI)
        {
            Angle_per -= 2 * PI;
        }

        else if (Angle_per < -PI)
        {
            Angle_per += 2 * PI;
        }

        DJIMotor_measure->realAngle = DJIMotor_measure->ecd* DJIMotors_ECD_TO_RAD /
                                      DJIMotors_ratio + Angle_per;

        //输出轴转了多少度
        if (DJIMotor_measure->realAngle >= PI)
        {
            DJIMotor_measure->realAngle -= 2 * PI;
        }

        else if (DJIMotor_measure->realAngle < -PI)
        {
            DJIMotor_measure->realAngle += 2 * PI;
        }
    }
		//6020绝对编码角度



    //帧率统计，数据更新标志位
    DJIMotor_measure->InfoUpdateFrame++;
    DJIMotor_measure->InfoUpdateFlag = 1;

    return 0;
}

int8_t bsp_DJIMotor_driver_init(struct bsp_DJIMotor_driver_t* p_container,

                                int8_t ( * pf_can_init)(void),
                                int8_t ( * pf_can_deinit)(void),
                                int8_t ( * pf_can_write)(void*, uint32_t id_type, uint32_t id, uint8_t* pdata),

                                void ( * pf_append_crc8)(uint8_t* pdata, uint16_t size),
                                void ( * pf_append_crc16)(uint8_t* pdata, uint32_t size),
                                uint8_t ( * pf_verify_crc16)(uint8_t* pdata, uint32_t size))
{
    bsp_DJIMotor_driver_t* p_DJIMotorDriver = p_container;

    //can drive
    if (pf_can_init   == NULL ||
            pf_can_deinit == NULL ||
            pf_can_write  == NULL)
    {

        return 0;

    }

    p_DJIMotorDriver->p_canDriverInterface.pf_init = pf_can_init;
    p_DJIMotorDriver->p_canDriverInterface.pf_deinit =  pf_can_deinit;
    p_DJIMotorDriver->p_canDriverInterface.pf_write = pf_can_write;

    //cap drive function
    p_DJIMotorDriver->pf_write =  bsp_DJIMotor_driver_write;
    p_DJIMotorDriver->pf_read  =  bsp_DJIMotor_driver_read;


    // init
    p_DJIMotorDriver->p_canDriverInterface.pf_init();
    return 0;
}


