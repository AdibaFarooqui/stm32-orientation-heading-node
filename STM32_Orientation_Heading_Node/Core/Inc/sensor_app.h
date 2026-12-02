#ifndef SENSOR_APP_H
#define SENSOR_APP_H
#include "FreeRTOS.h"
#include "task.h"
/* Called once before task creation, with the kernel initialised. */
void SensorApp_InitResources(void);
void SensorApp_AcquisitionTask(void *argument);
void SensorApp_LoggerTask(void *argument);
/* Register once after task creation, before the scheduler starts.
 * Used only by the existing logger runtime-statistics snapshot. */
void SensorApp_RegisterRuntimeTasks(TaskHandle_t sensor, TaskHandle_t logger);
#endif
