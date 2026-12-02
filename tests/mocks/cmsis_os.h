#ifndef MOCK_OS_H
#define MOCK_OS_H
#include <stdint.h>
typedef void *osThreadId_t;
#define osFlagsWaitAny 0U
#define osFlagsError 0x80000000U
#define osFlagsErrorTimeout 0xFFFFFFFEU
uint32_t osKernelGetTickCount(void);
uint32_t osKernelGetTickFreq(void);
osThreadId_t osThreadGetId(void);
uint32_t osThreadFlagsSet(osThreadId_t, uint32_t);
uint32_t osThreadFlagsClear(uint32_t);
uint32_t osThreadFlagsWait(uint32_t, uint32_t, uint32_t);
#endif
