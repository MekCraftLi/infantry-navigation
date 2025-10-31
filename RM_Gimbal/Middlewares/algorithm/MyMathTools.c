/**
 ***********************************************************************************************************************
 * @file           : MyMathTools.c
 * @brief          : 数学计算工具
 * @author         : 李嘉豪
 * @date           : 2025-04-12
 ***********************************************************************************************************************
 * @attention
 *
 * None
 *
 ***********************************************************************************************************************
 **/




/* ------- includes --------------------------------------------------------------------------------------------------*/

#include "bsp_dwt.h"
#include "MyMathTools.h"
#include "user_lib.h"
#include <math.h>





/* ------- typedef ---------------------------------------------------------------------------------------------------*/





/* ------- define ----------------------------------------------------------------------------------------------------*/





/* ------- macro -----------------------------------------------------------------------------------------------------*/





/* ------- variables -------------------------------------------------------------------------------------------------*/





/* ------- function prototypes ---------------------------------------------------------------------------------------*/





/* ------- function implement ----------------------------------------------------------------------------------------*/

// 初始化低通滤波器
void LowPassFilter_Init(LowPassFilterTypeDef* filter, float cutoff_freq, float sample_time) {
    // 计算滤波系数α（基于截止频率和采样时间）
    float rc            = 1.0f / (2 * PI * cutoff_freq);
    filter->alpha       = rc / (rc + sample_time);
    filter->prev_output = 0.0f;
}

float LowPassFilter_Update(LowPassFilterTypeDef* filter, float input) {
    filter->prev_output = filter->alpha * filter->prev_output + (1 - filter->alpha) * input;
    return filter->prev_output;
}

float sweepSin(float amp, float offset, float startFreq, float endFreq, float Cycle, float t) {
	float freqK = (endFreq - startFreq) / Cycle;
	
	return amp * sinf(freqK * t * 2 * PI * t) + offset;
}
