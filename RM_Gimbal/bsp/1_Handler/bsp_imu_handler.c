/**
 ******************************************************************************
 * @file    ins_task.c
 * @author  Wang Hongxi
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#include "QuaternionEKF.h"
#include "bsp_imu_handler.h"
#include "controller.h"
#include "tim.h"

INS_t INS;
IMU_Param_t IMU_Param;
PID_t TempCtrl = {0};
#define IMU_TASK_PRIO osPriorityNormal  // 优先级
#define IMU_STK_SIZE  256                    // 任务堆栈大小

const float xb[3] = {1, 0, 0};
const float yb[3] = {0, 1, 0};
const float zb[3] = {0, 0, 1};

uint32_t INS_DWT_Count = 0;
float dt = 0, t = 0;
uint8_t ins_debug_mode = 0;
float RefTemp          = 40;
bsp_imu_handler_t imu_handler;

float INS_vx,INS_vy;//使用滤波前的加速度进行积分得到的数据
float QEKF_INS_vx,QEKF_INS_vy;//使用滤波后的加速度进行积分得到的数据
float G_ax,G_ay,G_az;//滤波前数据相对于地面系的加速度
float QEKF_G_ax,QEKF_G_ay,QEKF_G_az;//滤波后数据相对于地面系的加速度


void QuaternionUpdate(float* q, float gx, float gy, float gz, float dt);
void QuaternionToEularAngle(float* q, float* Yaw, float* Pitch, float* Roll);
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float* q);
void BodyFrameToEarthFrame(const float* vecBF, float* vecEF, float* q);
void EarthFrameToBodyFrame(const float* vecEF, float* vecBF, float* q);
void IMU_Temperature_Ctrl(void);
void INS_Init(void);

static void IMU_Param_Correction(IMU_Param_t* param, float gyro[3],
                                 float accel[3]);
static uint32_t DWT_CNT_Thread;
void INS_Init(void) {
    IMU_Param.scale[X] = 1;
    IMU_Param.scale[Y] = 1;
    IMU_Param.scale[Z] = 1;
    IMU_Param.Yaw      = 0;
    IMU_Param.Pitch    = 0;
    IMU_Param.Roll     = 0;
    IMU_Param.flag     = 1;

    IMU_QuaternionEKF_Init(10, 0.001, 10000000, 1, 0);
    // imu heat init
    PID_Init(&TempCtrl, 2000, 300, 0, 1000, 20, 0, 0, 0, 0, 0, 0, 0);
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);

    INS.AccelLPF = 0.0085; // 不知道这个是啥参数
}


void IMU_Thread(void const* argument) {
    static uint32_t count  = 0;
    const float gravity[3] = {0, 0, 9.81f};
    BMI088_Init(BMI088_MODE);
    INS_Init();

    while (1) {
        dt = DWT_GetDeltaT(&INS_DWT_Count);
        t += dt;

        // ins update
        if ((count % 1) == 0) {
            BMI088_Read(&BMI088);

            INS.Accel[X] = BMI088.Accel[X];
            INS.Accel[Y] = BMI088.Accel[Y];
            INS.Accel[Z] = BMI088.Accel[Z];
            INS.Gyro[X]  = BMI088.Gyro[X];
            INS.Gyro[Y]  = BMI088.Gyro[Y];
            INS.Gyro[Z]  = BMI088.Gyro[Z];
            IMU_Param_Correction(&IMU_Param, INS.Gyro, INS.Accel);
            INS.atanxz = -atan2f(INS.Accel[X], INS.Accel[Z]) * 180 / PI;
            INS.atanyz = atan2f(INS.Accel[Y], INS.Accel[Z]) * 180 / PI;

            IMU_QuaternionEKF_Update(INS.Gyro[X], INS.Gyro[Y], INS.Gyro[Z],
                                     INS.Accel[X], INS.Accel[Y], INS.Accel[Z],
                                     dt);

            memcpy(INS.q, QEKF_INS.q, sizeof(QEKF_INS.q));

            BodyFrameToEarthFrame(xb, INS.xn, INS.q);
            BodyFrameToEarthFrame(yb, INS.yn, INS.q);
            BodyFrameToEarthFrame(
                zb, INS.zn,
                INS.q); // 把机体坐标系下的单位向量转换成了惯性系下的单位向量，不知道有啥用

            float gravity_b[3];
            EarthFrameToBodyFrame(
                gravity, gravity_b,
                INS.q); // 把惯性系下的重力加速度转化成机体系下的重力加速度

            for (uint8_t i = 0; i < 3; i++) // 机体加速度低通滤波
                INS.MotionAccel_b[i] =
                    (INS.Accel[i] - gravity_b[i]) * dt / (INS.AccelLPF + dt) +
                    INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + dt);

            BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n,
                                  INS.q); // 机体系测的机体加速度换到惯性系里面

            INS.Yaw           = QEKF_INS.Yaw; // 角度制
            INS.Pitch         = QEKF_INS.Pitch;
            INS.Roll          = QEKF_INS.Roll;
            INS.YawTotalAngle = QEKF_INS.YawTotalAngle;

            imu_handler.imuData.Yaw_Angle = INS.Yaw / ANGLE_TO_RAD;
            imu_handler.imuData.Pitch_Angle = INS.Pitch / ANGLE_TO_RAD;
            imu_handler.imuData.roll_Angle = INS.Roll / ANGLE_TO_RAD;

            imu_handler.imuData.Yaw_Speed   = INS.Gyro[Z];
            imu_handler.imuData.Pitch_Speed = INS.Gyro[X] ;
						imu_handler.imuData.roll_Speed =  INS.Gyro[Y] ;
        }

        // temperature control
        if ((count % 2) == 0) {
            // 500hz
            IMU_Temperature_Ctrl();
        }

        if ((count % 1000) == 0) {
            // 200hz
        }

        count++;
        imu_handler.runTime_Thread = DWT_GetDeltaT((void*)&DWT_CNT_Thread);
				imu_handler.check.InfoUpdateFrame++;
				imu_handler.check.InfoUpdateFlag = 1;
        vTaskDelay(1);
    }
}

/**
 * @brief        Update quaternion（四元数更新，实际没用到）
 */
void QuaternionUpdate(float* q, float gx, float gy, float gz, float dt) {
    float qa, qb, qc;

    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    qa = q[0];
    qb = q[1];
    qc = q[2];
    q[0] += (-qb * gx - qc * gy - q[3] * gz);
    q[1] += (qa * gx + qc * gz - q[3] * gy);
    q[2] += (qa * gy - qb * gz + q[3] * gx);
    q[3] += (qa * gz + qb * gy - qc * gx);
}

/**
 * @brief        Convert quaternion to eular angle
 */
void QuaternionToEularAngle(float* q, float* Yaw, float* Pitch, float* Roll) {
    *Yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                  2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f) *
           57.295779513f;
    *Pitch = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                    2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f) *
             57.295779513f;
    *Roll = asinf(2.0f * (q[0] * q[2] - q[1] * q[3])) * 57.295779513f;
}

/**
 * @brief        Convert eular angle to quaternion（欧拉角转换成四元数）
 */
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float* q) {
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;
    Yaw /= 57.295779513f;
    Pitch /= 57.295779513f;
    Roll /= 57.295779513f;
    cosPitch = arm_cos_f32(Pitch / 2);
    cosYaw   = arm_cos_f32(Yaw / 2);
    cosRoll  = arm_cos_f32(Roll / 2);
    sinPitch = arm_sin_f32(Pitch / 2);
    sinYaw   = arm_sin_f32(Yaw / 2);
    sinRoll  = arm_sin_f32(Roll / 2);
    q[0]     = cosPitch * cosRoll * cosYaw + sinPitch * sinRoll * sinYaw;
    q[1]     = sinPitch * cosRoll * cosYaw - cosPitch * sinRoll * sinYaw;
    q[2]     = sinPitch * cosRoll * sinYaw + cosPitch * sinRoll * cosYaw;
    q[3]     = cosPitch * cosRoll * sinYaw - sinPitch * sinRoll * cosYaw;
}

/**
 * @brief          Transform 3dvector from BodyFrame to
 * EarthFrame（机体坐标系转换为惯性系，四元数版）
 * @param[1]       vector in BodyFrame
 * @param[2]       vector in EarthFrame
 * @param[3]       quaternion
 */
void BodyFrameToEarthFrame(const float* vecBF, float* vecEF, float* q) {
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief          Transform 3dvector from EarthFrame to
 * BodyFrame（惯性系转换到机体系中，四元数版）
 * @param[1]       vector in EarthFrame
 * @param[2]       vector in BodyFrame
 * @param[3]       quaternion
 */
void EarthFrameToBodyFrame(const float* vecEF, float* vecBF, float* q) {
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}

static void
IMU_Param_Correction(IMU_Param_t* param, float gyro[3],
                     float accel[3]) // 把角速度和加速度由机体系换到惯性系
{
    static float lastYawOffset, lastPitchOffset, lastRollOffset;
    static float c_11, c_12, c_13, c_21, c_22, c_23, c_31, c_32, c_33;
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;

    if (fabsf(param->Yaw - lastYawOffset) > 0.001f ||
        fabsf(param->Pitch - lastPitchOffset) > 0.001f ||
        fabsf(param->Roll - lastRollOffset) > 0.001f || param->flag) {
        cosYaw   = arm_cos_f32(param->Yaw / 57.295779513f);
        cosPitch = arm_cos_f32(param->Pitch / 57.295779513f);
        cosRoll  = arm_cos_f32(param->Roll / 57.295779513f);
        sinYaw   = arm_sin_f32(param->Yaw / 57.295779513f);
        sinPitch = arm_sin_f32(param->Pitch / 57.295779513f);
        sinRoll  = arm_sin_f32(param->Roll / 57.295779513f);

        // 1.yaw(alpha) 2.pitch(beta) 3.roll(gamma)
        c_11        = cosYaw * cosRoll + sinYaw * sinPitch * sinRoll;
        c_12        = cosPitch * sinYaw;
        c_13        = cosYaw * sinRoll - cosRoll * sinYaw * sinPitch;
        c_21        = cosYaw * sinPitch * sinRoll - cosRoll * sinYaw;
        c_22        = cosYaw * cosPitch;
        c_23        = -sinYaw * sinRoll - cosYaw * cosRoll * sinPitch;
        c_31        = -cosPitch * sinRoll;
        c_32        = sinPitch;
        c_33        = cosPitch * cosRoll;
        param->flag = 0;
    }

    float gyro_temp[3];

    for (uint8_t i = 0; i < 3; i++)
        gyro_temp[i] = gyro[i] * param->scale[i];

    gyro[X] = c_11 * gyro_temp[X] + c_12 * gyro_temp[Y] + c_13 * gyro_temp[Z];
    gyro[Y] = c_21 * gyro_temp[X] + c_22 * gyro_temp[Y] + c_23 * gyro_temp[Z];
    gyro[Z] = c_31 * gyro_temp[X] + c_32 * gyro_temp[Y] + c_33 * gyro_temp[Z];

    float accel_temp[3];

    for (uint8_t i = 0; i < 3; i++)
        accel_temp[i] = accel[i];

    accel[X] =
        c_11 * accel_temp[X] + c_12 * accel_temp[Y] + c_13 * accel_temp[Z];
    accel[Y] =
        c_21 * accel_temp[X] + c_22 * accel_temp[Y] + c_23 * accel_temp[Z];
    accel[Z] =
        c_31 * accel_temp[X] + c_32 * accel_temp[Y] + c_33 * accel_temp[Z];
    // 坐标系变换,从机体系变换到惯性系中（姿态角表示）
    lastYawOffset   = param->Yaw;
    lastPitchOffset = param->Pitch;
    lastRollOffset  = param->Roll;
}

void IMU_Temperature_Ctrl(void) {
    PID_Calculate(&TempCtrl, BMI088.Temperature, RefTemp);

    __HAL_TIM_SetCompare(
        &htim10, TIM_CHANNEL_1,
        float_constrain(float_rounding(TempCtrl.Output), 0, UINT32_MAX));
}

int8_t bsp_imu_handler_init(void) {
    if (false != imu_handler.initFlag) {
        return 0;
    }

    /* 1,Init  mutex                            */


    /* 2,Init  queue                            */
    /* 3,Init  array                            */

    /* 4,Init  handler thread                   */
    if (pdPASS != xTaskCreate((TaskFunction_t)IMU_Thread,
                              "remote_txThreadhandle", IMU_STK_SIZE,
                              &imu_handler, IMU_TASK_PRIO,
                              &imu_handler.ThreadHandle)) {
   
     
        return 0;
    }


    /* 5, Init drive                            */

    // 5.1 bsp_usart_drive

    // 5,2 bsp_cap_drice

    imu_handler.initFlag = true;
    return 0;
}

void bsp_imu_handler_onlineCheck(void)	{
    if (imu_handler.check.InfoUpdateFrame < 1) {
        imu_handler.check.OffLineFlag = 1;
    } else {
        imu_handler.check.OffLineFlag = 0;
    }

    imu_handler.check.InfoUpdateFrame = 0;
}

void calculate_acceleration(float yaw_angle, float pitch_angle, float roll_angle,
                           float acc_x, float acc_y, float acc_z,
                           float *a_x, float *a_y) {
    // 计算欧拉角的三角函数值
    float cy = cosf(-yaw_angle);
    float sy = sinf(-yaw_angle);
    float cp = cosf(-pitch_angle);
    float sp = sinf(-pitch_angle);
    float cr = cosf(-roll_angle);
    float sr = sinf(-roll_angle);

    // 计算旋转矩阵R的元素（世界坐标系->机器人坐标系）
    float R00 = cy * cp;
    float R01 = cy * sp * sr - sy * cr;
    float R02 = cy * sp * cr + sy * sr;
    float R10 = sy * cp;
    float R11 = sy * sp * sr + cy * cr;
    float R12 = sy * sp * cr - cy * sr;
    float R20 = -sp;
    float R21 = cp * sr;
    float R22 = cp * cr;

    // 使用旋转矩阵的转置将加速度从机器人坐标系转换到世界坐标系
    // v = R^T * [acc_x, acc_y, acc_z]^T
    float vx = R00 * acc_x + R10 * acc_y + R20 * acc_z;
    float vy = R01 * acc_x + R11 * acc_y + R21 * acc_z;
    float vz = R02 * acc_x + R12 * acc_y + R22 * acc_z;

    // 重力向量在世界坐标系中为(0,0,g_norm)，运动加速度 = 转换后的加速度 - 重力向量
    // 水平方向运动加速度即为vx和vy（Z轴分量vz - g_norm不需要）
    *a_x = vx;
    *a_y = vy;
}
													 
void imu_speed_calc()
{
		static uint32_t Accel_I_time;
		static uint32_t DWT_CNT_GETrealspeed;
		Accel_I_time = DWT_GetDeltaT(&DWT_CNT_GETrealspeed);
    calculate_acceleration(imu_handler.imuData.Yaw_Angle,imu_handler.imuData.Pitch_Angle,imu_handler.imuData.roll_Angle,
													 INS.Accel[1] , INS.Accel[0] , INS.Accel[2] ,
													 &G_ax , &G_ay );
		calculate_acceleration(imu_handler.imuData.Yaw_Angle,imu_handler.imuData.Pitch_Angle,imu_handler.imuData.roll_Angle,
													 QEKF_INS.Accel[1] , QEKF_INS.Accel[0] , QEKF_INS.Accel[2] ,
													 &QEKF_G_ax , &QEKF_G_ay );
		QEKF_INS_vx += Accel_I_time * QEKF_G_ax;
		QEKF_INS_vy += Accel_I_time * QEKF_G_ay;
		INS_vx += Accel_I_time * G_ax;
		INS_vy += Accel_I_time * G_ay;
    
	  
}
