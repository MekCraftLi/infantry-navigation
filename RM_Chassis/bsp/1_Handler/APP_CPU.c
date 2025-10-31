#include "APP_CPU.h"

//使用CPU，需在CUBE中将Run time and task stats gathering related definitions中的功能都打开

/*******************************数据定义************************************/
uint32_t g_osRuntimeCounter;
/*******************************函数声明************************************/
void CPU_Init(void);
void CPU_IRQHandler(void);
/*******************************接口赋值*************************************/
APP_CPU_Fun_t APP_CPU_Fun = APP_CPU_FunGroundInit;
#undef APP_CPU_FunGroundInit
/*****************************************************************************/

void CPU_Init(void) {
    BSP_TIM_Fun.tim_init(CPU_HTIM);
}

//中断服务函数
void CPU_IRQHandler(void)
{
    if(BSP_TIM_Fun.tim_getITUpdateFlag(CPU_HTIM)==SET) //溢出中断
    {
        g_osRuntimeCounter++;
    }
    BSP_TIM_Fun.tim_clearITUpdateFlag(CPU_HTIM);  //清除中断标志位
}
void configureTimerForRunTimeStats(void)
{
    g_osRuntimeCounter = 0;
}
unsigned long getRunTimeCounterValue(void)
{
    return g_osRuntimeCounter;
}
