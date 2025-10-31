#include "Task_CPU.h"
//与DWT功能功能公用
//void CPU_task(void const * argument)
//{
//    uint8_t CPU_RunInfo[400];
//    while(1){
//
//     memset(CPU_RunInfo,0,400); //信息缓冲区清零

//	vTaskList((char *)&CPU_RunInfo); //获取任务运行时间信息

//	//printf("任务名   任务状态   优先级   剩余栈   任务序号\r\n");
//	//printf("%s", CPU_RunInfo);


//	memset(CPU_RunInfo,0,400); //信息缓冲区清零

//	vTaskGetRunTimeStats((char *)&CPU_RunInfo);

//	//printf("任务名         运行计数         使用率\r\n");
//	//printf("%s", CPU_RunInfo);
//
//    vTaskDelay(1000);
//    }
//}


