#ifndef INIT_H
#define INIT_H

#define OMNI_GIMBAL             1
#define RUDDER_GIMBAL           2
#define OMNI_GIMBAL_NEO         3


#define VOL_YAW                 1
#define CUR_YAW                 2

#define GIMBAL                  RUDDER_GIMBAL//OMNI_GIMBAL_NEO
#define YAW_MODE                CUR_YAW
#define DEBUG_MODE
// PC和MCU通信是否使用USB
#define USB_MODE                0
/*
******************************************************************************
    gimbal_task.h中修改内容，包括YAW轴初始值，PITCH轴最大上下角度
******************************************************************************
*/
#define G_GIMBAL_YAW_ECD_TO_RAD 0.000766990394f
// 步兵云台2
#if GIMBAL == RUDDER_GIMBAL
#define PITCH_PCCOMPSWITCH                0UL
#define PITCH_GCOMPSWITCH                 1UL
#define YAW_GYROCOMPSWITCH                1UL
#define YAW_PCCOMPSWITCH                  1UL


#define GIMBAL_TASK_DELAY_TIME            1

#define G_GIMBAL_YAW_OFFSET_ECD           6958

// 看绝对值角度
#define G_GIMBAL_PITCH_ABSOLUTE_ANGLE_MAX 1.05f
#define G_GIMBAL_PITCH_ABSOLUTE_ANGLE_MIN 0.07f

// 遥控器与鼠标灵敏度（正负号代表方向）
#define G_YAW_MOUSE_RATIO                 0.000008f
#define G_YAW_RC_RATIO                    0.000005f
#define G_PITCH_MOUSE_RATIO               0.000003f // 6
#define G_PITCH_RC_RATIO                  0.000005f


// yaw速度环PID参数以及PID最大输出，积分输出
#define YAW_SPEED_PID_KP           3000.0f  // 6000
#define YAW_SPEED_PID_KI           0.0f
#define YAW_SPEED_PID_KD           0.9f
#define YAW_SPEED_PID_MAX_OUT      16384.0f
#define YAW_SPEED_PID_MAX_IOUT      2500.0f

// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出
#define YAW_ANGLE_PID_KP                30.0f  //30
#define YAW_ANGLE_PID_KI                0.0f //0
#define YAW_ANGLE_PID_KD                3.0f
#define YAW_ANGLE_PID_MAX_OUT           9.0f //10
#define YAW_ANGLE_PID_MAX_IOUT          0.3f


#define PC_YAW_CURRENT_KP                 600

// yaw速度环PID参数以及PID最大输出，积分输出
#define PC_CONTINUE_YAW_SPEED_PID_KP               15000.0f // 25000
#define PC_CONTINUE_YAW_SPEED_PID_KI               0.0f     //0
#define PC_CONTINUE_YAW_SPEED_PID_KD               0.0f  //50
#define PC_CONTINUE_YAW_SPEED_PID_MAX_OUT      16384.0f
#define PC_CONTINUE_YAW_SPEED_PID_MAX_IOUT         0.0f  //0

// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出

#define PC_CONTINUE_YAW_ANGLE_PID_KP               30.0f //30
#define PC_CONTINUE_YAW_ANGLE_PID_KI               0.0f //0
#define PC_CONTINUE_YAW_ANGLE_PID_KD               0.0f //0 
#define PC_CONTINUE_YAW_ANGLE_PID_MAX_OUT          9.0f // 9
#define PC_CONTINUE_YAW_ANGLE_PID_MAX_IOUT         0.0f // 0


// yaw速度环PID参数以及PID最大输出，积分输出

#define PC_SINGLE_YAW_SPEED_PID_KP               20000.0f 
#define PC_SINGLE_YAW_SPEED_PID_KI               0.0f     
#define PC_SINGLE_YAW_SPEED_PID_KD               0.0f  
#define PC_SINGLE_YAW_SPEED_PID_MAX_OUT      	 16384.0f
#define PC_SINGLE_YAW_SPEED_PID_MAX_IOUT         0.0f  //0



// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出

#define PC_SINGLE_YAW_ANGLE_PID_KP               80.0f 
#define PC_SINGLE_YAW_ANGLE_PID_KI               0.0f 
#define PC_SINGLE_YAW_ANGLE_PID_KD               0.1f 
#define PC_SINGLE_YAW_ANGLE_PID_MAX_OUT          9.0f 
#define PC_SINGLE_YAW_ANGLE_PID_MAX_IOUT         0.0f 

// yaw速度环PID参数以及PID最大输出，积分输出
#define PC_SIGN_YAW_SPEED_PID_KP               20000.0f // 6000
#define PC_SIGN_YAW_SPEED_PID_KI               000.0f
#define PC_SIGN_YAW_SPEED_PID_KD               0.0f
#define PC_SIGN_YAW_SPEED_PID_MAX_OUT          16384.0f
#define PC_SIGN_YAW_SPEED_PID_MAX_IOUT         4000.0f

// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出

#define PC_SIGN_YAW_ANGLE_PID_KP               25.8f // 45.0f  //50
#define PC_SIGN_YAW_ANGLE_PID_KI               0.0f // 0.1f //2
#define PC_SIGN_YAW_ANGLE_PID_KD               0.0065f // 1.0f
#define PC_SIGN_YAW_ANGLE_PID_MAX_OUT          9.0f // 15
#define PC_SIGN_YAW_ANGLE_PID_MAX_IOUT         0.3f // 1

#define PITCH_MIT_PID_KP                  200.0f
#define PITCH_MIT_PID_KD                  5.0f
#define PITCH_MIT_ACCEL_K                 0.1f


// pitch角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出
#define PITCH_ANGLE_PID_KP                0.0f
#define PITCH_ANGLE_PID_KI                25.0f
#define PITCH_ANGLE_PID_KD                0.0f
#define PITCH_ANGLE_PID_MAX_OUT           5.0f
#define PITCH_ANGLE_PID_MAX_IOUT          5.0f



// pitch轴力矩
#define G_PITCH_M                         1.68f  // kg
#define G_PITCH_L                         0.043f // m
#define G_GRAVITY                         9.8f
#define G_KT                              0.87f // N*m/A小米电机力矩电流转换系数
#define G_ALPHA                           0.4f

// 拨弹盘速度
#define G_BULLET_SPEED_SET                23.5f

// 摩擦轮线速度
#define G_SHOOT_BULLET_MUZZLE_VELOCITY    18.8f // 19.4f


#define G_FRICTION_WHEEL_RADIUS           0.03f
#define G_SHOOT_FIRE_SPEED                G_SHOOT_BULLET_MUZZLE_VELOCITY / G_FRICTION_WHEEL_RADIUS


#define TRIGGER_SPEED_PID_KP_CON         1000.0f
#define TRIGGER_SPEED_PID_KI_CON     	  0.0f
#define TRIGGER_SPEED_PID_KD_CON         1.0f
#define TRIGGER_SPEED_PID_MAX_OUT_CON    10000.0f
#define TRIGGER_SPEED_PID_MAX_IOUT_CON  100.0f

#define TRIGGER_ANGLE_PID_KP_CON        20.0f
#define TRIGGER_ANGLE_PID_KI_CON    	 0.1f
#define TRIGGER_ANGLE_PID_KD_CON        1.0f
#define TRIGGER_ANGLE_PID_MAX_OUT_CON    10.0f
#define TRIGGER_ANGLE_PID_MAX_IOUT_CON   1.0f

// 拨弹轮电机速度环，角度环PID
#define TRIGGER_SPEED_PID_KP_SIGN         1000.0f
#define TRIGGER_SPEED_PID_KI_SIGN        0.0f
#define TRIGGER_SPEED_PID_KD_SIGN         1.0f
#define TRIGGER_SPEED_PID_MAX_OUT_SIGN    10000.0f
#define TRIGGER_SPEED_PID_MAX_IOUT_SIGN   100.0f

 #define TRIGGER_ANGLE_PID_KP_SIGN             50.0f //50
 #define TRIGGER_ANGLE_PID_KI_SIGN              0.0f
 #define TRIGGER_ANGLE_PID_KD_SIGN              0.2f
 #define TRIGGER_ANGLE_PID_MAX_OUT_SIGN         30.0f
 #define TRIGGER_ANGLE_PID_MAX_IOUT_SIGN        5.0f
 
#define TRIGGER_SPEED_PID_KP_FU        1000.0f
#define TRIGGER_SPEED_PID_KI_FU         0.0f
#define TRIGGER_SPEED_PID_KD_FU         1.0f
#define TRIGGER_SPEED_PID_MAX_OUT_FU    10000.0f
#define TRIGGER_SPEED_PID_MAX_IOUT_FU   100.0f

#define TRIGGER_ANGLE_PID_KP_FU        20.0f
#define TRIGGER_ANGLE_PID_KI_FU      0.1f
#define TRIGGER_ANGLE_PID_KD_FU         1.0f
#define TRIGGER_ANGLE_PID_MAX_OUT_FU    10.0f
#define TRIGGER_ANGLE_PID_MAX_IOUT_FU   1.0f

// 摩擦轮电机速度环PID
#define FRIC_SPEED_PID_KP               220.0f
#define FRIC_SPEED_PID_KI               5.0f
#define FRIC_SPEED_PID_KD               0.50f
#define FRIC_SPEED_PID_MAX_OUT          15000.0f
#define FRIC_SPEED_PID_MAX_IOUT         2000.0f


#define ADJUSTTRIGGETCURRENT              600.0f
#endif // RUDDER_GIMBAL
/*
--------------------------------------------------------------------------------
*/

#if GIMBAL == OMNI_GIMBAL


#define G_GIMBAL_YAW_OFFSET_ECD             836
// 看绝对值角度
#define G_GIMBAL_PITCH_ABSOLUTE_ANGLE_MAX   0.64f
#define G_GIMBAL_PITCH_ABSOLUTE_ANGLE_MIN   -0.36f //-0.38f

// yaw速度环PID参数以及PID最大输出，积分输出
#define G_YAW_SPEED_PID_KP                  35000.0f
#define G_YAW_SPEED_PID_KI                  3000.0f
#define G_YAW_SPEED_PID_KD                  0.5f
#define G_YAW_SPEED_PID_MAX_OUT             25000.0f
#define G_YAW_SPEED_PID_MAX_IOUT            1000.0f
// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出
#define G_YAW_ABSOLUTE_ANGLE_PID_KP         16.0f
#define G_YAW_ABSOLUTE_ANGLE_PID_KI         0.002f
#define G_YAW_ABSOLUTE_ANGLE_PID_KD         0.12f
#define G_YAW_ABSOLUTE_ANGLE_PID_MAX_OUT    9.0f
#define G_YAW_ABSOLUTE_ANGLE_PID_MAX_IOUT   0.3f


// pitch角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出
#define G_PITCH_ABSOLUTE_ANGLE_PID_KP       0.1f
#define G_PITCH_ABSOLUTE_ANGLE_PID_KI       0.1f
#define G_PITCH_ABSOLUTE_ANGLE_PID_KD       0.0f
#define G_PITCH_ABSOLUTE_ANGLE_PID_MAX_OUT  6.0f
#define G_PITCH_ABSOLUTE_ANGLE_PID_MAX_IOUT 0.1f
// pitch速度环PID参数以及PID最大输出，积分输出
#define G_PITCH_SPEED_PID_KP                60.0f
#define G_PITCH_SPEED_PID_KI                0.5f
#define G_PITCH_SPEED_PID_KD                0.001f
#define G_PITCH_SPEED_PID_MAX_OUT           10.0f
#define G_PITCH_SPEED_PID_MAX_IOUT          0.3f

// pitch轴力矩
#define G_PITCH_M                           1.2f  // kg
#define G_PITCH_L                           0.04f // m
#define G_GRAVITY                           9.8f
#define G_KT                                0.87f // N*m/A小米电机力矩电流转换系数
#define G_ALPHA                             0.1f

// 拨弹盘速度
#define G_BULLET_SPEED_SET                  23.5f
// 摩擦轮线速度
#define G_SHOOT_BULLET_MUZZLE_VELOCITY      19.5f


#define G_FRICTION_WHEEL_RADIUS             0.03f
#define G_SHOOT_FIRE_SPEED                  -G_SHOOT_BULLET_MUZZLE_VELOCITY / G_FRICTION_WHEEL_RADIUS
// 拨弹轮电机速度环，角度环PID
#define G_TRIGGER_SPEED_PID_KP              1500.0f
#define G_TRIGGER_SPEED_PID_KI              3.0f
#define G_TRIGGER_SPEED_PID_KD              0.0f
#define G_TRIGGER_SPEED_PID_MAX_OUT         10000.0f
#define G_TRIGGER_SPEED_PID_MAX_IOUT        100.0f
#define G_TRIGGER_ANGLE_PID_KP              20.0f
#define G_TRIGGER_ANGLE_PID_KI              0.0f
#define G_TRIGGER_ANGLE_PID_KD              0.0f
#define G_TRIGGER_ANGLE_PID_MAX_OUT         6.0f
#define G_TRIGGER_ANGLE_PID_MAX_IOUT        0.08f
// 摩擦轮电机速度环PID
#define G_FRIC_SPEED_PID_KP                 300.0f
#define G_FRIC_SPEED_PID_KI                 5.0f
#define G_FRIC_SPEED_PID_KD                 0.01f
#define G_FRIC_SPEED_PID_MAX_OUT            15000.0f
#define G_FRIC_SPEED_PID_MAX_IOUT           2000.0f

#endif // OMNI_GIMBAL

/*
--------------------------------------------------------------------------------
*/
#if GIMBAL == OMNI_GIMBAL_NEO

#define PITCH_PCCOMPSWITCH                0UL //P轴前馈
#define PITCH_GCOMPSWITCH                 1UL //P轴重补
#define YAW_GYROCOMPSWITCH                1UL// 小陀螺
#define YAW_PCCOMPSWITCH                  1UL //前馈


#define GIMBAL_TASK_DELAY_TIME            1


#define G_GIMBAL_YAW_OFFSET_ECD           4587
// 看绝对值角度
#define G_GIMBAL_PITCH_ABSOLUTE_ANGLE_MAX 1.05f
#define G_GIMBAL_PITCH_ABSOLUTE_ANGLE_MIN 0.04f //

// 遥控器与鼠标灵敏度（正负号代表方向）
#define G_YAW_MOUSE_RATIO                 0.000002f
#define G_YAW_RC_RATIO                    0.000005f
#define G_PITCH_MOUSE_RATIO               0.000003f
#define G_PITCH_RC_RATIO                  0.000005f

// yaw速度环PID参数以及PID最大输出，积分输出
#define YAW_SPEED_PID_KP           6000.0f  // 6000
#define YAW_SPEED_PID_KI           0.0f
#define YAW_SPEED_PID_KD           0.9f
#define YAW_SPEED_PID_MAX_OUT      16384.0f
#define YAW_SPEED_PID_MAX_IOUT      2500.0f

// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出
#define YAW_ANGLE_PID_KP                30.0f  //30
#define YAW_ANGLE_PID_KI                0.0f //0
#define YAW_ANGLE_PID_KD                3.0f
#define YAW_ANGLE_PID_MAX_OUT           9.0f //10
#define YAW_ANGLE_PID_MAX_IOUT          0.3f


#define PC_CONTINUE_YAW_CURRENT_KP                 500

// yaw速度环PID参数以及PID最大输出，积分输出
#define PC_CONTINUE_YAW_SPEED_PID_KP               25000.0f // 6000
#define PC_CONTINUE_YAW_SPEED_PID_KI               0.0f
#define PC_CONTINUE_YAW_SPEED_PID_KD               0.0f
#define PC_CONTINUE_YAW_SPEED_PID_MAX_OUT          16384.0f
#define PC_CONTINUE_YAW_SPEED_PID_MAX_IOUT         4000.0f

// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出

#define PC_CONTINUE_YAW_ANGLE_PID_KP               25.8f // 45.0f  //50
#define PC_CONTINUE_YAW_ANGLE_PID_KI               0.0f // 0.1f //2
#define PC_CONTINUE_YAW_ANGLE_PID_KD               0.00f // 1.0f
#define PC_CONTINUE_YAW_ANGLE_PID_MAX_OUT          9.0f // 15
#define PC_CONTINUE_YAW_ANGLE_PID_MAX_IOUT         0.3f // 1.0


// 单发PC模式
#define PC_SINGLE_YAW_SPEED_PID_KP               25000.0f // 25000
#define PC_SINGLE_YAW_SPEED_PID_KI               0.0f     //0
#define PC_SINGLE_YAW_SPEED_PID_KD               0.0f  //50
#define PC_SINGLE_YAW_SPEED_PID_MAX_OUT    		  16384.0f
#define PC_SINGLE_YAW_SPEED_PID_MAX_IOUT         0.0f  //0

// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出

#define PC_SINGLE_YAW_ANGLE_PID_KP               20.0f //30
#define PC_SINGLE_YAW_ANGLE_PID_KI               0.0f //0
#define PC_SINGLE_YAW_ANGLE_PID_KD               0.0f //0 
#define PC_SINGLE_YAW_ANGLE_PID_MAX_OUT          9.0f // 9
#define PC_SINGLE_YAW_ANGLE_PID_MAX_IOUT         0.0f // 0


// yaw速度环PID参数以及PID最大输出，积分输出
#define PC_SIGN_YAW_SPEED_PID_KP               20000.0f // 6000
#define PC_SIGN_YAW_SPEED_PID_KI               000.0f
#define PC_SIGN_YAW_SPEED_PID_KD               0.0f
#define PC_SIGN_YAW_SPEED_PID_MAX_OUT          16384.0f
#define PC_SIGN_YAW_SPEED_PID_MAX_IOUT         4000.0f

// yaw角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出

#define PC_SIGN_YAW_ANGLE_PID_KP               25.8f // 45.0f  //50
#define PC_SIGN_YAW_ANGLE_PID_KI               0.0f // 0.1f //2
#define PC_SIGN_YAW_ANGLE_PID_KD               0.00f // 1.0f
#define PC_SIGN_YAW_ANGLE_PID_MAX_OUT          9.0f // 15
#define PC_SIGN_YAW_ANGLE_PID_MAX_IOUT         0.3f // 1.0


#define PC_YAW_CURRENT_KP                           600


// pitch角度环角度由陀螺仪解算PID参数以及PID最大输出，积分输出
#define PITCH_ANGLE_PID_KP             0.5f
#define PITCH_ANGLE_PID_KI             5.0f

#define PITCH_ANGLE_PID_KD             0.01f
#define PITCH_ANGLE_PID_MAX_OUT        6.0f
#define PITCH_ANGLE_PID_MAX_IOUT       6.0f


#define PITCH_MIT_PID_KP               30.0f
#define PITCH_MIT_PID_KD               2.0f
#define PITCH_MIT_ACCEL_K              0.1f
// pitch轴力矩
#define G_PITCH_M                      0.61f     // kg
#define G_PITCH_L                      0.004469f // m
#define G_GRAVITY                      9.8f

#define G_BULLET_SPEED_SET             23.5f

// 摩擦轮线速度
#define G_SHOOT_BULLET_MUZZLE_VELOCITY 18.4f // 19.4f //19.5f


#define G_FRICTION_WHEEL_RADIUS        0.03f
#define G_SHOOT_FIRE_SPEED             G_SHOOT_BULLET_MUZZLE_VELOCITY / G_FRICTION_WHEEL_RADIUS


// 拨弹轮电机速度环，角度环PID


#define TRIGGER_SPEED_PID_KP_CON         1000.0f
#define TRIGGER_SPEED_PID_KI_CON       0.0f
#define TRIGGER_SPEED_PID_KD_CON         1.0f
#define TRIGGER_SPEED_PID_MAX_OUT_CON    10000.0f
#define TRIGGER_SPEED_PID_MAX_IOUT_CON  100.0f

#define TRIGGER_ANGLE_PID_KP_CON        20.0f
#define TRIGGER_ANGLE_PID_KI_CON    	 0.1f
#define TRIGGER_ANGLE_PID_KD_CON        1.0f
#define TRIGGER_ANGLE_PID_MAX_OUT_CON    10.0f
#define TRIGGER_ANGLE_PID_MAX_IOUT_CON   1.0f

// 拨弹轮电机速度环，角度环PID
#define TRIGGER_SPEED_PID_KP_SIGN         1000.0f
#define TRIGGER_SPEED_PID_KI_SIGN        0.0f
#define TRIGGER_SPEED_PID_KD_SIGN         1.0f
#define TRIGGER_SPEED_PID_MAX_OUT_SIGN    10000.0f
#define TRIGGER_SPEED_PID_MAX_IOUT_SIGN   100.0f

 #define TRIGGER_ANGLE_PID_KP_SIGN             50.0f //50
 #define TRIGGER_ANGLE_PID_KI_SIGN              0.0f
 #define TRIGGER_ANGLE_PID_KD_SIGN              0.2f
 #define TRIGGER_ANGLE_PID_MAX_OUT_SIGN         30.0f
 #define TRIGGER_ANGLE_PID_MAX_IOUT_SIGN        5.0f
 
#define TRIGGER_SPEED_PID_KP_FU        1000.0f
#define TRIGGER_SPEED_PID_KI_FU         0.0f
#define TRIGGER_SPEED_PID_KD_FU         1.0f
#define TRIGGER_SPEED_PID_MAX_OUT_FU    10000.0f
#define TRIGGER_SPEED_PID_MAX_IOUT_FU   100.0f

#define TRIGGER_ANGLE_PID_KP_FU        20.0f
#define TRIGGER_ANGLE_PID_KI_FU   	   0.1f
#define TRIGGER_ANGLE_PID_KD_FU         1.0f
#define TRIGGER_ANGLE_PID_MAX_OUT_FU    10.0f
#define TRIGGER_ANGLE_PID_MAX_IOUT_FU   1.0f



//  摩擦轮电机速度环PID
#define FRIC_SPEED_PID_KP            220.0f
#define FRIC_SPEED_PID_KI            5.0f
#define FRIC_SPEED_PID_KD            0.50f
#define FRIC_SPEED_PID_MAX_OUT       15000.0f
#define FRIC_SPEED_PID_MAX_IOUT      2000.0f


#define ADJUSTTRIGGETCURRENT           400.0f
#endif

#endif
