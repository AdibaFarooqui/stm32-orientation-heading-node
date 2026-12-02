/* RTOS composition: task creation, priorities and stack sizes live here.
 * SensorApp owns its queues, acquisition state and task implementations. */
#include "app_freertos.h"
#include "cmsis_os.h"
#include "main.h"
#include "sensor_app.h"

/* Create resources before starting either task. Stack sizes below are bytes.
 * SensorApp implements the task bodies; this module defines their RTOS attributes. */
void App_RTOS_Init(void)
{
    const osThreadAttr_t acquisition = {
        .name = "irqSensor", .priority = osPriorityAboveNormal, .stack_size = 3072U};
    const osThreadAttr_t logger = {
        .name = "irqLogger", .priority = osPriorityNormal, .stack_size = 4096U};
    SensorApp_InitResources();
    osThreadId_t sensor = osThreadNew(SensorApp_AcquisitionTask, NULL, &acquisition);
    osThreadId_t log = osThreadNew(SensorApp_LoggerTask, NULL, &logger);
    if (!sensor || !log)
        Error_Handler();
    SensorApp_RegisterRuntimeTasks((TaskHandle_t)sensor, (TaskHandle_t)log);
}
