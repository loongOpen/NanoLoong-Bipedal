#include <stdint.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <stdio.h>
#include <sys/time.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include <time.h> 
#include "sys_time.h"

volatile float Cycle_T[GET_TIME_NUM][4];
struct timeval tv;

uint32_t GetSysTime_us(void)
{
	register uint32_t ms;
	uint32_t value;
	struct timespec ts_mono;
	/* 治本：计时基准由墙钟(gettimeofday/CLOCK_REALTIME)改为 CLOCK_MONOTONIC。
	   与 hardware/control 保持一致，避免系统校时步进跳变影响 sys_dt / 录制节奏计时。 */
	clock_gettime(CLOCK_MONOTONIC, &ts_mono);
	ms = ts_mono.tv_sec * 1000000 + ts_mono.tv_nsec / 1000; 
	value = ms;
	return value;
}

float Get_Cycle_T(int item)
{
	Cycle_T[item][OLD] = Cycle_T[item][NOW];
	Cycle_T[item][NOW] = (float)GetSysTime_us() / 1000000.0f;
	if (Cycle_T[item][NOW] > Cycle_T[item][OLD])
	{
		Cycle_T[item][NEW] = ((Cycle_T[item][NOW] - Cycle_T[item][OLD]));
		Cycle_T[item][DT_LAST] = Cycle_T[item][NEW];
	}
	else
		Cycle_T[item][NEW] = Cycle_T[item][DT_LAST];

	return Cycle_T[item][NEW];
}

void Cycle_Time_Init()
{
	int i;
	for (i = 0; i < GET_TIME_NUM; i++)
	{
		Get_Cycle_T(i);
	}
}