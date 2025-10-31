#ifndef TD_H
#define TD_H
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>


typedef struct
{
		float h;
	  float h0;
		float N0;
		float r;
	  float fhan;
		float ddx;
	  float dx;
		float x;
} TD_t;

extern void TD_init(TD_t *td,float r,float N0,float h,float x);
extern float TD_calc(TD_t *td,float v);
#endif


