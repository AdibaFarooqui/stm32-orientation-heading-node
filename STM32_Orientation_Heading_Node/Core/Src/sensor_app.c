/* Sensor application: data-ready acquisition, IT I2C, calibration and fusion.
 * ISR timestamps identify GPIO edges, not sensor conversion midpoints.
 * Event queues do not retain sensor history: these devices are read without FIFO.
 */
#include "sensor_app.h"
#include "timers.h"
#include "heading_reference.h"
#include "i2c_async.h"
#include "main.h"
#include "cmsis_os.h"
#include "sensor_io.h"
#include "telemetry.h"
#include "fusion_irq.h"
#include "calibration.h"
#include <math.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

/* Runtime accounting is kept with the other application diagnostics.
 * The two CPUStats_Clock functions are FreeRTOS port hooks declared in
 * FreeRTOSConfig.h. Formatting and storage remain private to this module.
 * 100 kHz DWT-derived counter; fixed core clock, normal 1 ms tick, no debug
 * halts/tickless sleep during measurement. Runtime wraps after 11.93 hours.
 * The markers delimit the runtime-accounting implementation. */
/* CPU_RUNTIME_BEGIN */
static uint32_t last_cycle, cpu_cycle_remainder, runtime_ticks, cycles_per_tick;
static TaskHandle_t sensor_task, logger_task;

void CPUStats_ClockInit(void)
{
    if (SystemCoreClock == 0U || SystemCoreClock % 100000U != 0U)
    {
        Error_Handler();
        return;
    }
    cycles_per_tick = SystemCoreClock / 100000U;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    /* Do not reset CYCCNT: other debugging tools may also read it. */
    last_cycle = DWT->CYCCNT;
    cpu_cycle_remainder = 0U;
    runtime_ticks = 0U;
}
uint32_t CPUStats_ClockRead(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (cycles_per_tick != 0U)
    {
        const uint32_t now = DWT->CYCCNT;
        const uint32_t delta = now - last_cycle;
        last_cycle = now;
        runtime_ticks += delta / cycles_per_tick;
        cpu_cycle_remainder += delta % cycles_per_tick;

        if (cpu_cycle_remainder >= cycles_per_tick)
        {
            cpu_cycle_remainder -= cycles_per_tick;
            ++runtime_ticks;
        }
    }
    const uint32_t value = runtime_ticks;
    __set_PRIMASK(mask);
    return value;
}
void vApplicationTickHook(void)
{
    (void)CPUStats_ClockRead();
}
void SensorApp_RegisterRuntimeTasks(TaskHandle_t sensor, TaskHandle_t logger)
{
    /* Set once, before osKernelStart. */
    sensor_task = sensor;
    logger_task = logger;
}
static int CPUStats_Format(char *line, size_t capacity)
{
    if (!sensor_task || !logger_task)
        return -1;
    uint32_t counters[4], total, tick, count;
    TaskHandle_t handles[4] = {sensor_task, logger_task, xTaskGetIdleTaskHandle(),
                               xTimerGetTimerDaemonTaskHandle()};
    const uint32_t begin = DWT->CYCCNT;
    /* Fixed four-task topology. Avoid uxTaskGetSystemState's stack scan.
     * IRQs remain enabled; scheduling is suspended only for this short snapshot.
     * Counters exclude each task's unfinished current run slice. Window-to-window
     * totals can therefore differ slightly from 100%; do not normalise away. */
    vTaskSuspendAll();
    for (unsigned i = 0U; i < 4U; ++i)
    {
        TaskStatus_t info;
        vTaskGetInfo(handles[i], &info, pdFALSE, eRunning);
        counters[i] = info.ulRunTimeCounter;
    }
    total = CPUStats_ClockRead();
    tick = (uint32_t)xTaskGetTickCount();
    count = (uint32_t)uxTaskGetNumberOfTasks();
    const uint32_t elapsed = DWT->CYCCNT - begin;
    (void)xTaskResumeAll();
    const uint32_t snapshot_us = elapsed / (SystemCoreClock / 1000000U);
    return snprintf(line, capacity, "U,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n", (unsigned long)tick,
                    (unsigned long)total, (unsigned long)counters[0], (unsigned long)counters[1],
                    (unsigned long)counters[2], (unsigned long)counters[3],
                    (unsigned long)snapshot_us, (unsigned long)count);
}
/* CPU_RUNTIME_END */

extern UART_HandleTypeDef huart2;
typedef struct
{
    uint32_t us, source;
} Event;
typedef struct
{
    uint32_t kind, seq, source, edge, start, work, flags;
    int16_t values[6];
    uint32_t imu_edges, mag_edges, event_drops, output_drops, i2c_errors;
    uint32_t empty_events, pins, sensor_stack, late_events;
    /* F and B records never need both payloads; sharing storage keeps the
     * output queue at the previous packet size rather than growing the heap. */
    union
    {
        struct
        {
            OrientationOutput orientation;
            uint32_t bias_state, bias_n, bias_attempt, bias_timeouts, bias_rejected, bias_reason;
            float bias_dps[3];
        } fusion;
        struct
        {
            I2CA_Stats bus;
            uint32_t resyncs;
        } diagnostics;
    } payload;
} Packet;
_Static_assert(sizeof(Packet) <= 152U, "Telemetry packet exceeds v2 queue budget");
static osMessageQueueId_t events, output;
static volatile uint32_t imu_edges, mag_edges, event_drops;
static uint32_t output_drops, i2c_errors, empty_events, late_events, resyncs;
static FusionIRQ fusion; /* persistent state outside the task stack */
/* Engineering guard, not a claim of a sensor FIFO: reject delayed events
 * before attributing a current register value to an old edge timestamp. */
#define MAX_EVENT_AGE_US 5000U
static long scaled(float value, float factor)
{
    return isfinite(value) ? (long)lroundf(value * factor) : (long)INT32_MIN;
}

static uint32_t now_us(void)
{
    return TIM2->CNT;
}
/* Interrupt-side work is limited to timestamping, counters and a non-blocking enqueue. */
static void edge(uint32_t source)
{
    Event e = {now_us(), source};
    if (source == 1U)
        ++imu_edges;
    else
        ++mag_edges;
    if (osMessageQueuePut(events, &e, 0U, 0U) != osOK)
        ++event_drops;
}
/* Priority 5 is permitted to use FreeRTOS ISR queue operations. Both sources
 * have the same preemption priority, so their shared counter cannot nest. */
void EXTI9_5_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_5) != 0U)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5);
        edge(1U);
    }
}
void EXTI0_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_0) != 0U)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);
        edge(2U);
    }
}
static void setup_clock_and_pins(void)
{
    uint32_t hz = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U)
        hz *= 2U;
    if (hz % 1000000U != 0U)
        Error_Handler();
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->CR1 = 0U;
    TIM2->PSC = hz / 1000000U - 1U;
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CNT = 0U;
    TIM2->CR1 = TIM_CR1_CEN;
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_NOPULL;
    g.Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOC, &g);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5U, 0U);
    HAL_NVIC_SetPriority(EXTI0_IRQn, 5U, 0U);
}
/* Telemetry never blocks acquisition. Count an output drop if the queue is full. */
static void send(Packet *p)
{
    if (osMessageQueuePut(output, p, 0U, 0U) != osOK)
        ++output_drops;
}
/* Own sensor initialisation, register transfers and estimator updates.
 * Each event is checked for fresh data before calibration and fusion. */
void SensorApp_AcquisitionTask(void *arg)
{
    (void)arg;
    osDelay(200U);
    if (osKernelGetTickFreq() != 1000U)
        Error_Handler();
    /* Initialise accelerometer */
    if (lsm6ds0_init_accel_only() != HAL_OK)
    {
        dbg_printf("# INIT_FAILED: LSM6DS0 ACCEL\r\n");
        Error_Handler();
        return;
    }

    /* Enable gyroscope */
    if (lsm6ds0_enable_gyro_combo() != HAL_OK)
    {
        dbg_printf("# INIT_FAILED: LSM6DS0 GYRO\r\n");
        Error_Handler();
        return;
    }

    /* Initialise magnetometer */
    if (lis3mdl_init() != HAL_OK)
    {
        dbg_printf("# INIT_FAILED: LIS3MDL MAG\r\n");
        Error_Handler();
        return;
    }

    dbg_printf("# All sensors initialised successfully\r\n");
    setup_clock_and_pins();
    if (SensorIO_EnableGyroIRQ() != HAL_OK)
    {
        dbg_printf("# IRQ_V1 ROUTE_FAILED\r\n");
        Error_Handler();
    }
    dbg_printf(
        "# IRQ_COMPASS_V4_CPU_V2 baud=460800 IMU=PB5 MAG=PC0 quaternion=magnetic_ENU declination_mdeg=1252 WMM2025 date=2026-10-31 lat=52.205 lon=0.119 alt_km=0\r\n");
    SensorIO_SetRuntimeTimeout();
    /* Drain pre-existing data with NVIC disabled. Enable without clearing a
     * new pending edge after these reads; otherwise an asserted line could stall. */
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5 | GPIO_PIN_0);
    int16_t v[6];
    uint8_t fresh;
    if (lsm6ds0_read_accel_raw(v, v + 1, v + 2) != HAL_OK)
        ++i2c_errors;
    if (lsm6ds0_read_gyro_raw(v, v + 1, v + 2) != HAL_OK)
        ++i2c_errors;
    if (lis3mdl_read_raw(v, v + 1, v + 2, &fresh) != HAL_OK)
        ++i2c_errors;
    if (SensorIO_EnableAsync() != HAL_OK)
    {
        dbg_printf("# ASYNC_INIT_FAILED\r\n");
        Error_Handler();
        return;
    }
    FusionIRQ_Init(&fusion, osKernelGetTickCount());
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    uint32_t seq = 0U, report = osKernelGetTickCount();
    uint32_t orientation_report = report, observed_drops = 0U;
    uint32_t last_edge_ms[2] = {report, report}, last_resync_ms[2] = {report, report};
    for (;;)
    {
        Event e;
        if (osMessageQueueGet(events, &e, NULL, 10U) == osOK)
        {
            Packet p = {0};
            p.kind = 1U;
            p.seq = ++seq;
            p.source = e.source & 0x7FU;
            p.edge = e.us;
            p.start = now_us();
            uint32_t recovery = (e.source & 0x80U) != 0U;
            if (!recovery)
                last_edge_ms[p.source - 1U] = osKernelGetTickCount();
            uint32_t errors_before = i2c_errors;
            uint8_t status = 0U;
            if (p.source == 1U)
            {
                if (SensorIO_ReadImuStatus(&status) != HAL_OK)
                    ++i2c_errors;
                else
                {
                    if (status & 1U)
                    {
                        if (lsm6ds0_read_accel_raw(p.values, p.values + 1, p.values + 2) == HAL_OK)
                            p.flags |= 1U;
                        else
                            ++i2c_errors;
                    }
                    if (status & 2U)
                    {
                        if (lsm6ds0_read_gyro_raw(p.values + 3, p.values + 4, p.values + 5) ==
                            HAL_OK)
                            p.flags |= 2U;
                        else
                            ++i2c_errors;
                    }
                }
            }
            else
            {
                if (lis3mdl_read_raw(p.values, p.values + 1, p.values + 2, &status) != HAL_OK)
                    ++i2c_errors;
                else if (status)
                    p.flags |= 4U;
            }
            if (p.flags == 0U)
                ++empty_events;
            /* An event queue contains timestamps, not historical sensor readings.
             * A transfer failure yields no flag for that sensor. A queue overflow
             * or excessive event age explicitly invalidates the estimator. */
            uint32_t drops = event_drops;
            if (drops != observed_drops)
            {
                observed_drops = drops;
                FusionIRQ_Gap(&fusion);
            }
            if (recovery)
            {
                p.flags |= 64U; /* Explicit recovery read, not a physical IRQ sample. */
                if (p.source == 1U || i2c_errors != errors_before)
                    FusionIRQ_Gap(&fusion);
            }
            else if (i2c_errors != errors_before)
            {
                p.flags |= 32U;
                FusionIRQ_Gap(&fusion);
            }
            else if ((uint32_t)(p.start - p.edge) > MAX_EVENT_AGE_US ||
                     (uint32_t)(now_us() - p.edge) >= (p.source == 1U ? 8000U : 12000U))
            {
                ++late_events;
                p.flags |= 128U;
                FusionIRQ_Gap(&fusion);
            }
            else
            {
                FusionIRQ_Feed(&fusion, p.edge, osKernelGetTickCount(), p.source, p.flags,
                               p.values);
            }
            /* Elapsed read + calibration + bias + fusion, including preemption. */
            p.work = now_us() - p.start;
            send(&p);
        }
        uint32_t tick = osKernelGetTickCount();
        /* Do not compare current time against old events still awaiting service. */
        if (osMessageQueueGetCount(events) == 0U)
            FusionIRQ_Health(&fusion, now_us(), tick);
        /* Exception-path resynchronisation only: an unread DRDY may stay high
         * after an error and never produce another rising edge. Drain at most
         * once per source per 250 ms while that source has been silent >50 ms.
         * These reads never enter fusion and never count as observed IRQ edges. */
        if (osMessageQueueGetCount(events) == 0U)
        {
            for (unsigned j = 0; j < 2U; j++)
            {
                if ((uint32_t)(tick - last_edge_ms[j]) > 50U &&
                    (uint32_t)(tick - last_resync_ms[j]) >= 250U)
                {
                    Event recovery_event = {now_us(), (j + 1U) | 0x80U};
                    last_resync_ms[j] = tick;
                    if (osMessageQueuePut(events, &recovery_event, 0U, 0U) == osOK)
                        ++resyncs;
                }
            }
        }
        if ((uint32_t)(tick - orientation_report) >= 100U)
        {
            orientation_report = tick;
            Packet p = {0};
            p.kind = 3U;
            p.start = now_us();
            p.payload.fusion.orientation = fusion.orientation.out;
            p.payload.fusion.bias_state = (uint32_t)fusion.bias.state;
            p.payload.fusion.bias_n = fusion.bias.n;
            p.payload.fusion.bias_attempt = fusion.bias.attempt;
            p.payload.fusion.bias_timeouts = fusion.bias.timeouts;
            p.payload.fusion.bias_rejected = fusion.bias.rejected;
            p.payload.fusion.bias_reason = fusion.bias.reason;
            Calibration_GetGyroBias(p.payload.fusion.bias_dps);
            send(&p);
        }
        if ((uint32_t)(tick - report) >= 1000U)
        {
            report = tick;
            Packet p = {0};
            p.kind = 2U;
            p.seq = seq;
            p.start = now_us();
            /* Snapshot shared counters with both IRQs masked for a few loads. */
            uint32_t mask = __get_PRIMASK();
            __disable_irq();
            p.imu_edges = imu_edges;
            p.mag_edges = mag_edges;
            p.event_drops = event_drops;
            __set_PRIMASK(mask);
            p.output_drops = output_drops;
            p.i2c_errors = i2c_errors;
            p.empty_events = empty_events;
            p.late_events = late_events;
            p.pins = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) ? 1U : 0U) |
                     (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) ? 2U : 0U);
            p.sensor_stack = osThreadGetStackSpace(osThreadGetId());
            send(&p);
            BSP_LED_Toggle(LED_GREEN);
            Packet b = {0};
            b.kind = 4U;
            b.start = now_us();
            b.payload.diagnostics.resyncs = resyncs;
            I2CA_GetStats(&b.payload.diagnostics.bus);
            send(&b);
        }
    }
}
/* Consume output packets and own runtime UART formatting/transmission.
 * Keep I/S/F/B/U field order and scaling aligned with the MATLAB readers. */
void SensorApp_LoggerTask(void *arg)
{
    (void)arg;
    uint32_t uart_errors = 0U;
    for (;;)
    {
        Packet p;
        char line[360];
        int n;
        if (osMessageQueueGet(output, &p, NULL, osWaitForever) != osOK)
            continue;
        if (p.kind == 1U)
        {
            n = snprintf(line, sizeof(line), "I,%lu,%lu,%lu,%lu,%lu,%lu,%d,%d,%d,%d,%d,%d\r\n",
                         (unsigned long)p.seq, (unsigned long)p.source, (unsigned long)p.edge,
                         (unsigned long)(p.start - p.edge), (unsigned long)p.work,
                         (unsigned long)p.flags, p.values[0], p.values[1], p.values[2], p.values[3],
                         p.values[4], p.values[5]);
        }
        else if (p.kind == 3U)
        {
            const OrientationOutput *o = &p.payload.fusion.orientation;
            const float true_heading = HeadingReference_TrueDegrees(
                o->heading_deg, HEADING_DECLINATION_DEG_EAST, (o->valid & 6U) == 6U);
            n = snprintf(
                line, sizeof(line),
                "F,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld\r\n",
                (unsigned long)p.start, (unsigned long)p.payload.fusion.orientation.state,
                (unsigned long)p.payload.fusion.orientation.valid,
                (unsigned long)p.payload.fusion.orientation.resets,
                scaled(p.payload.fusion.orientation.roll_deg, 1000),
                scaled(p.payload.fusion.orientation.pitch_deg, 1000),
                scaled(p.payload.fusion.orientation.heading_deg, 1000),
                scaled(p.payload.fusion.orientation.q[0], 1000000),
                scaled(p.payload.fusion.orientation.q[1], 1000000),
                scaled(p.payload.fusion.orientation.q[2], 1000000),
                scaled(p.payload.fusion.orientation.q[3], 1000000),
                (unsigned long)p.payload.fusion.bias_state, (unsigned long)p.payload.fusion.bias_n,
                (unsigned long)p.payload.fusion.bias_attempt,
                (unsigned long)p.payload.fusion.bias_timeouts,
                (unsigned long)p.payload.fusion.bias_rejected,
                (unsigned long)p.payload.fusion.bias_reason,
                scaled(p.payload.fusion.bias_dps[0], 1000000),
                scaled(p.payload.fusion.bias_dps[1], 1000000),
                scaled(p.payload.fusion.bias_dps[2], 1000000), scaled(true_heading, 1000),
                scaled(HEADING_DECLINATION_DEG_EAST, 1000));
        }
        else if (p.kind == 4U)
        {
            n = snprintf(line, sizeof(line),
                         "B,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
                         (unsigned long)p.start, (unsigned long)p.payload.diagnostics.bus.started,
                         (unsigned long)p.payload.diagnostics.bus.completed,
                         (unsigned long)p.payload.diagnostics.bus.errors,
                         (unsigned long)p.payload.diagnostics.bus.timeouts,
                         (unsigned long)p.payload.diagnostics.bus.start_failures,
                         (unsigned long)p.payload.diagnostics.bus.recoveries,
                         (unsigned long)p.payload.diagnostics.bus.recovery_failures,
                         (unsigned long)p.payload.diagnostics.bus.unexpected_callbacks,
                         (unsigned long)p.payload.diagnostics.bus.backoffs,
                         (unsigned long)p.payload.diagnostics.bus.last_error,
                         (unsigned long)p.payload.diagnostics.bus.state,
                         (unsigned long)p.payload.diagnostics.resyncs);
        }
        else
        {
            n = snprintf(line, sizeof(line),
                         "S,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
                         (unsigned long)p.start, (unsigned long)p.seq, (unsigned long)p.imu_edges,
                         (unsigned long)p.mag_edges, (unsigned long)p.event_drops,
                         (unsigned long)p.output_drops, (unsigned long)p.i2c_errors,
                         (unsigned long)uart_errors, (unsigned long)p.empty_events,
                         (unsigned long)p.pins, (unsigned long)p.sensor_stack,
                         (unsigned long)osThreadGetStackSpace(osThreadGetId()),
                         (unsigned long)p.late_events);
        }
        if (n < 0 || (size_t)n >= sizeof(line))
        {
            ++uart_errors;
            continue;
        }
        if (HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)n, 20U) != HAL_OK)
            ++uart_errors;
        if (p.kind == 4U)
        { /* One extra record per one-second B report. */
            n = CPUStats_Format(line, sizeof(line));
            if (n <= 0 || (size_t)n >= sizeof(line))
            {
                ++uart_errors;
                continue;
            }
            if (HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)n, 20U) != HAL_OK)
                ++uart_errors;
        }
    }
}
/* Create the timestamp-event and telemetry queues before task creation. */
void SensorApp_InitResources(void)
{
    events = osMessageQueueNew(32U, sizeof(Event), NULL);
    output = osMessageQueueNew(16U, sizeof(Packet), NULL);
    if (!events || !output)
        Error_Handler();
}
