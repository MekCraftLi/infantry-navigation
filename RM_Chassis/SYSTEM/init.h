#ifndef _INIT_H_
#define _INIT_H_


#define RUDDER_CHASSIS   1
#define OMNI_CHASSIS     2
#define OMNI_CHASSIS_NEO 3


#define CHASSIS          RUDDER_CHASSIS//RUDDER_CHASSIS

#define DEBUG_MODE
#define FAST_UI_MODE     1


#if CHASSIS == OMNI_CHASSIS_NEO

// 功能码	
#define POWERCONTROL_SWITCH                 1UL
#define CAP_EN_OPENFLAG                     0UL // 电容使能开关
#define CAP_USE_OPENFLAG                    0UL // 电容使用开关
#define CAP_SUPER_OPENFLAG                  0UL // 电容飞坡开关

#define ASSAUL_SWITCH                       1UL
#define WOUNDED_SWITCH                      1UL
#define SPEEDMATCHSWITCH                    1UL
#define GYROANGLEFIXSWITCH                  1UL
#define GRAVITYFEEDFORWARDSWITCH            1UL  
#define AUTOGYRO_SWITCH                     0UL
#define DYNAMICGRYO_SWITCH                  1UL    //变速小陀螺

// 摇杆阈值
#define G_RC_FORWARDBACK_VALUE              300L
#define G_RC_RIGHTLEFT_VALUE                300L

// 遥控器前进摇杆（max 660）转化成车体前进速度（m/s）的比例
#define G_CHASSIS_RC_VX_RATIO               0.003f
// 遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define G_CHASSIS_RC_VY_RATIO               0.003f
// 遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define G_CHASSIS_RC_WZ_RATIO               -0.008f


// 控制任务运行周期
#define G_CHASSIS_TASK_DELAY_TIME           2.0f
// 直走

// 小陀螺模式旋转速度
// 2 转/S   50W
// 谐波加速
#define G_CHASSIS_VX_SPEED_ADD_EN           1UL
#define G_CHASSIS_VY_SPEED_ADD_EN           1UL
#define G_CHASSIS_WZ_SPEED_ADD_EN           0UL
// 谐波减速
#define G_CHASSIS_VX_SPEED_RED_EN           0UL
#define G_CHASSIS_VY_SPEED_RED_EN           0UL
#define G_CHASSIS_WZ_SPEED_RED_EN           0UL

#define G_CHASSIS_VX_SPEED_LIMIT            5.0f // 大于飞坡速度
#define G_CHASSIS_VY_SPEED_LIMIT            5.0f
#define G_CHASSIS_WZ_SPEED_LIMIT            3.0f //

#define G_CHASSIS_VX_SPEED_ADD              5.0f
#define G_CHASSIS_VY_SPEED_ADD              5.0f
#define G_CHASSIS_WZ_SPEED_ADD              3.0f

#define G_CHASSIS_VX_SPEED_REDUCE           2.5f
#define G_CHASSIS_VY_SPEED_REDUCE           2.5f
#define G_CHASSIS_WZ_SPEED_REDUCE           3.0f

// 功率谐波
#define G_CHASSIS_POWER_EN                  1UL

#define G_CHASSIS_POWER_LIMIT               300u
#define G_CHASSIS_POWER_ADD                 150u
#define G_CHASSIS_POWER_START               50u

// 底盘重心修正
#define G_WHEEL_CORRECT                     0.0f
// 轮距
#define G_CHASSIS_WHEEL_X                   0.3075f
// 轴距
#define G_CHASSIS_WHEEL_Y                   0.3075f

// PID
// 驱动轮速度PID
#define G_MOTOR_DRIVE_SPEED_PID_KP          2000.0f // 2000
#define G_MOTOR_DRIVE_SPEED_PID_KI          25.0f
#define G_MOTOR_DRIVE_SPEED_PID_KD          1.0f
#define G_MOTOR_DRIVE_SPEED_PID_MAX_OUT     16000.0f
#define G_MOTOR_DRIVE_SPEED_PID_MAX_IOUT    1500.0f
// 舵轮速度PID
#define G_MOTOR_RUDDER_SPEED_PID_KP         100.0f // 300
#define G_MOTOR_RUDDER_SPEED_PID_KI         0.0f
#define G_MOTOR_RUDDER_SPEED_PID_KD         0.0f // 0.1
#define G_MOTOR_RUDDER_SPEED_PID_MAX_OUT    30000.0f
#define G_MOTOR_RUDDER_SPEED_PID_MAX_IOUT   2000.0f
// 舵轮角度PID
#define G_MOTOR_RUDDER_ANGLE_PID_KP         300.0f
#define G_MOTOR_RUDDER_ANGLE_PID_KI         0.0f
#define G_MOTOR_RUDDER_ANGLE_PID_KD         1.0f
#define G_MOTOR_RUDDER_ANGLE_PID_MAX_OUT    100.0f
#define G_MOTOR_RUDDER_ANGLE_PID_MAX_IOUT   5.0f


// 底盘旋转角度PID
#define G_CHASSIS_FOLLOW_ANGLE_PID_KP       1.5f //
#define G_CHASSIS_FOLLOW_ANGLE_PID_KI       0.0f
#define G_CHASSIS_FOLLOW_ANGLE_PID_KD       0.05f
#define G_CHASSIS_FOLLOW_ANGLE_PID_MAX_OUT  10.0f
#define G_CHASSIS_FOLLOW_ANGLE_PID_MAX_IOUT 0.1f

#define G_DRIVE_WHEEL_RADIUS                0.08f // 单位：米

// 将云台枪口朝向正前方（正X轴），记录编码器的值
#define G_MOTOR_YAW_OFFSET_ECD              4587


// 电机码盘值最大以及中值
#define G_HALF_ECD_RANGE                    4096
#define G_ECD_RANGE                         8191
// 电机编码值转化成角度值（2*PI/8192）
#define G_MOTOR_YAW_ECD_TO_RAD              0.000766990394f

// 电机编码值转化成角度值（2*PI/8192）
#define G_MOTOR_RUDDER_ECD_TO_RAD           0.000766990394f
// 裁判系统比赛设置
// 功率缓存上限
#define BUFFER_ENERGY_LIMIT                 60L
// 默认的功率上限
#define POWER_LIMIT                         45L
/*
********************************************************************************
*/

#elif CHASSIS == RUDDER_CHASSIS
// 功能码
// 功能码

#define CAP_EN_OPENFLAG                     1UL // 电容使能开关
#define CAP_USE_OPENFLAG                    0UL // 电容使用开关
#define CAP_SUPER_OPENFLAG                  0UL // 电容飞坡开关



#define POWERCONTROL_SWITCH                 1UL
#define ASSAUL_SWITCH                       1UL
#define WOUNDED_SWITCH                      1UL
#define AUTOGYRO_SWITCH                     0UL
#define DYNAMICGRYO_SWITCH                  1UL  //变速小陀螺
#define SPEEDMATCHSWITCH                    1UL  
#define GYROANGLEFIXSWITCH                  1UL  //小陀螺移动补偿
#define GRAVITYFEEDFORWARDSWITCH            0UL  //重力补偿 （舵步不需要）

// 摇杆阈值
#define G_RC_FORWARDBACK_VALUE              300L
#define G_RC_RIGHTLEFT_VALUE                300L

// 遥控器前进摇杆（max 660）转化成车体前进速度（m/s）的比例
#define G_CHASSIS_RC_VX_RATIO               0.003f
// 遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define G_CHASSIS_RC_VY_RATIO               0.003f
// 遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define G_CHASSIS_RC_WZ_RATIO               -0.008f


// 控制任务运行周期
#define G_CHASSIS_TASK_DELAY_TIME           2
// 直走

// 小陀螺模式旋转速度
// 2 转/S   50W
// 谐波加速
#define G_CHASSIS_VX_SPEED_ADD_EN           0UL
#define G_CHASSIS_VY_SPEED_ADD_EN           0UL
#define G_CHASSIS_WZ_SPEED_ADD_EN           1UL
// 谐波减速
#define G_CHASSIS_VX_SPEED_RED_EN           0UL
#define G_CHASSIS_VY_SPEED_RED_EN           0UL
#define G_CHASSIS_WZ_SPEED_RED_EN           1UL

#define G_CHASSIS_VX_SPEED_LIMIT            5.0f // 大于飞坡速度
#define G_CHASSIS_VY_SPEED_LIMIT            5.0f
#define G_CHASSIS_WZ_SPEED_LIMIT            3.0f //

#define G_CHASSIS_VX_SPEED_ADD              10.0f
#define G_CHASSIS_VY_SPEED_ADD              2.5f
#define G_CHASSIS_WZ_SPEED_ADD              10.0f

#define G_CHASSIS_VX_SPEED_REDUCE           20.0f
#define G_CHASSIS_VY_SPEED_REDUCE           15.0f
#define G_CHASSIS_WZ_SPEED_REDUCE           10.0f

// 功率谐波
#define G_CHASSIS_POWER_EN                  0UL

#define G_CHASSIS_POWER_LIMIT               300u
#define G_CHASSIS_POWER_ADD                 200u
#define G_CHASSIS_POWER_START               50u

// 底盘重心修正
#define G_WHEEL_CORRECT                     0.0f
// 轮距
#define G_CHASSIS_WHEEL_X                   0.335f //333
// 轴距
#define G_CHASSIS_WHEEL_Y                   0.324f //324

// PID
// 驱动轮速度PID
#define G_MOTOR_DRIVE_SPEED_PID_KP          1800.0f
#define G_MOTOR_DRIVE_SPEED_PID_KI          0.00f
#define G_MOTOR_DRIVE_SPEED_PID_KD          0.1f
#define G_MOTOR_DRIVE_SPEED_PID_MAX_OUT     16000.0f
#define G_MOTOR_DRIVE_SPEED_PID_MAX_IOUT    1500.0f

// 舵轮速度PID
#define G_MOTOR_RUDDER_SPEED_PID_KP         1200.0f 
#define G_MOTOR_RUDDER_SPEED_PID_KI         0.0f
#define G_MOTOR_RUDDER_SPEED_PID_KD         0.8f 
#define G_MOTOR_RUDDER_SPEED_PID_MAX_OUT    25000.0f
#define G_MOTOR_RUDDER_SPEED_PID_MAX_IOUT   2000.0f
// 舵轮角度PID
#define G_MOTOR_RUDDER_ANGLE_PID_KP         26.0f // 300
#define G_MOTOR_RUDDER_ANGLE_PID_KI         0.5f
#define G_MOTOR_RUDDER_ANGLE_PID_KD         0.1f
#define G_MOTOR_RUDDER_ANGLE_PID_MAX_OUT    20.0f
#define G_MOTOR_RUDDER_ANGLE_PID_MAX_IOUT   1.0f

// 底盘旋转角度PID
#define G_CHASSIS_FOLLOW_ANGLE_PID_KP       1.5f
#define G_CHASSIS_FOLLOW_ANGLE_PID_KI       0.0f
#define G_CHASSIS_FOLLOW_ANGLE_PID_KD       0.05f
#define G_CHASSIS_FOLLOW_ANGLE_PID_MAX_OUT  8.0f
#define G_CHASSIS_FOLLOW_ANGLE_PID_MAX_IOUT 0.1f

// 驱动轮半径（M）
#define G_DRIVE_WHEEL_RADIUS                0.06f

// 将云台枪口朝向正前方（正X轴），记录编码器的值

#define G_MOTOR_YAW_OFFSET_ECD           7577
#define G_MOTOR_YAW_OFFSET_ECD_BACK      3500 

// 将电机放在轮子外侧，朝向正前方（正X轴），记录编码器的值
#define G_MOTOR_RUDDER_OFFSET_ECD_1       4520     // M1 0X201 
#define G_MOTOR_RUDDER_OFFSET_ECD_2       5745 // M2 0X202 
#define G_MOTOR_RUDDER_OFFSET_ECD_3       6469  // M3 0X203 
#define G_MOTOR_RUDDER_OFFSET_ECD_4       3777     // M4 0X204 



// 电机码盘值最大以及中值
#define G_HALF_ECD_RANGE                    4096
#define G_ECD_RANGE                         8191

// 电机编码值转化成角度值（2*PI/8192）
#define G_MOTOR_YAW_ECD_TO_RAD              0.000766990394f

// 电机编码值转化成角度值（2*PI/8192）
#define G_MOTOR_RUDDER_ECD_TO_RAD           0.000766990394f
// 裁判系统比赛设置
// 功率缓存上限
#define BUFFER_ENERGY_LIMIT                 60L
// 默认的功率上限
#define POWER_LIMIT                         45L


/*
********************************************************************************
*/


#elif CHASSIS == OMNI_CHASSIS



// 控制任务运行周期
#define G_CHASSIS_TASK_DELAY_TIME           2
// 直走

// 小陀螺模式旋转速度
// 1 转/S   50W
// 2 转/S   100W
#define G_CHASSIS_VX_SPEED_LIMIT            6.0f // 5
#define G_CHASSIS_VY_SPEED_LIMIT            6.0f
#define G_CHASSIS_WZ_SPEED_LIMIT            3.0f // 2

#define G_CHASSIS_VX_ADD_TIME               1.0f // 1
#define G_CHASSIS_VY_ADD_TIME               1.0f // 1
#define G_CHASSIS_WZ_ADD_TIME               10.0f

#define G_CHASSIS_VX_REDUCE_TIME            1.0f
#define G_CHASSIS_VY_REDUCE_TIME            1.0f
#define G_CHASSIS_WZ_REDUCE_TIME            10.0f

// 底盘重心修正
#define G_WHEEL_CORRECT                     0.0f
// 轮距
#define G_CHASSIS_WHEEL_X                   0.3145f
// 轴距
#define G_CHASSIS_WHEEL_Y                   0.3145f

// PID
// 驱动轮速度PID
#define G_MOTOR_DRIVE_SPEED_PID_KP          2000.0f // 2000
#define G_MOTOR_DRIVE_SPEED_PID_KI          25.0f
#define G_MOTOR_DRIVE_SPEED_PID_KD          1.0f
#define G_MOTOR_DRIVE_SPEED_PID_MAX_OUT     16000.0f
#define G_MOTOR_DRIVE_SPEED_PID_MAX_IOUT    1500.0f
// 舵轮速度PID
#define G_MOTOR_RUDDER_SPEED_PID_KP         100.0f // 300
#define G_MOTOR_RUDDER_SPEED_PID_KI         0.0f
#define G_MOTOR_RUDDER_SPEED_PID_KD         0.0f // 0.1
#define G_MOTOR_RUDDER_SPEED_PID_MAX_OUT    30000.0f
#define G_MOTOR_RUDDER_SPEED_PID_MAX_IOUT   2000.0f
// 舵轮角度PID
#define G_MOTOR_RUDDER_ANGLE_PID_KP         300.0f
#define G_MOTOR_RUDDER_ANGLE_PID_KI         0.0f
#define G_MOTOR_RUDDER_ANGLE_PID_KD         1.0f
#define G_MOTOR_RUDDER_ANGLE_PID_MAX_OUT    100.0f
#define G_MOTOR_RUDDER_ANGLE_PID_MAX_IOUT   5.0f

// 底盘旋转角度PID
#define G_CHASSIS_FOLLOW_ANGLE_PID_KP       2.1f //
#define G_CHASSIS_FOLLOW_ANGLE_PID_KI       0.0f
#define G_CHASSIS_FOLLOW_ANGLE_PID_KD       0.1f
#define G_CHASSIS_FOLLOW_ANGLE_PID_MAX_OUT  10.0f
#define G_CHASSIS_FOLLOW_ANGLE_PID_MAX_IOUT 0.1f

#define G_DRIVE_WHEEL_RADIUS                0.065f // 单位：米

// 将云台枪口朝向正前方（正X轴），记录编码器的值
#define G_MOTOR_YAW_OFFSET_ECD              5586
#define G_MOTOR_YAW_OFFSET_ECD_DIAGON       6002
// 将电机放在轮子外侧，朝向正前方（正X轴），记录编码器的值
#define G_MOTOR_RUDDER_OFFSET_ECD_1         450  // M1 0X201 前右
#define G_MOTOR_RUDDER_OFFSET_ECD_2         3272 // M2 0X202 前左
#define G_MOTOR_RUDDER_OFFSET_ECD_3         1220 // M3 0X203 后左
#define G_MOTOR_RUDDER_OFFSET_ECD_4         8177 // M4 0X204 后右

// 电机码盘值最大以及中值
#define G_HALF_ECD_RANGE                    4096
#define G_ECD_RANGE                         8191
// 电机编码值转化成角度值（2*PI/8192）
#define G_MOTOR_ECD_TO_RAD                  0.000766990394f

// 遥控器前进摇杆（max 660）转化成车体前进速度（m/s）的比例
#define G_CHASSIS_RC_VX_RATIO               0.003f
// 遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define G_CHASSIS_RC_VY_RATIO               0.003f
// 遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define G_CHASSIS_RC_WZ_RATIO               -0.008f

#endif

#endif
