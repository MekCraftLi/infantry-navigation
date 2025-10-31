#ifndef _APP_CPU_H
#define _APP_CPU_H
#include "bsp_tim.h"

#define CPU_HTIM &htim11


#define APP_CPU_FunGroundInit    \
{                                   \
    &CPU_Init,                     \
    &CPU_IRQHandler,               \
}

typedef struct
{
    void (*CPU_Init)(void);
    void (*CPU_IRQHandler)(void);
} APP_CPU_Fun_t;

extern APP_CPU_Fun_t APP_CPU_Fun;
#endif
