#include <stdint.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/time.h>
#include <string.h>
#include <math.h>
#include <time.h> 
#include "sys_time.h"

volatile float Cycle_T[GET_TIME_NUM][4];
struct timeval tv;

uint32_t GetSysTime_us(void)
{
	uint32_t ms;
	uint32_t value;
	struct timespec ts_mono;
	/* 治本：计时基准由墙钟(gettimeofday/CLOCK_REALTIME)改为 CLOCK_MONOTONIC。
	   系统墙钟会被校时/网络同步步进跳变(实测单次可达上百秒)，使 Get_Cycle_T
	   计算出虚假的超长 rx_dt / 循环 dt，进而误判电机掉线与共享内存超时并连锁
	   触发保护断使能摔倒。单调钟不受校时影响，返回值仍截断为 uint32_t(us)，
	   Get_Cycle_T 的回绕兜底(NOW<=OLD 时沿用 DT_LAST)行为保持不变。 */
	clock_gettime(CLOCK_MONOTONIC, &ts_mono);
	ms = ts_mono.tv_sec * 1000000 + ts_mono.tv_nsec / 1000; 
	value = ms;
	return value;
}

float Get_T_Trig(void)
{
    return (float)GetSysTime_us() / 1000000.0f;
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
