/* Host checks using mocked HAL/RTOS calls. These exercise service control flow,
 * not electrical bus recovery or target scheduling. */
#include "i2c_async.h"
#include "cmsis_os.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
I2C_HandleTypeDef hi2c1;
static uint32_t tick, flags;
static int scenario, enabled = 1, reset_count, wait_count, init_fail;
static osThreadId_t current = (void *)1;
static uint8_t *buffer;
static uint16_t length;
uint32_t osKernelGetTickCount(void)
{
    return tick;
}
uint32_t osKernelGetTickFreq(void)
{
    return 1000;
}
osThreadId_t osThreadGetId(void)
{
    return current;
}
uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t f)
{
    assert(id == (void *)1);
    flags |= f;
    return flags;
}
uint32_t osThreadFlagsClear(uint32_t f)
{
    uint32_t old = flags;
    flags &= ~f;
    return old;
}
static void complete(void)
{
    assert(buffer);
    memset(buffer, 0x5A, length);
    HAL_I2C_MemRxCpltCallback(&hi2c1);
}
uint32_t osThreadFlagsWait(uint32_t f, uint32_t options, uint32_t timeout)
{
    (void)options;
    assert(timeout == 5);
    ++wait_count;
    if (!flags)
    {
        if (scenario == 0)
        {
            tick++;
            complete();
        }
        else if (scenario == 2)
        {
            tick++;
            hi2c1.error = 4;
            HAL_I2C_ErrorCallback(&hi2c1);
        }
        else
        {
            tick += timeout;
            return osFlagsErrorTimeout;
        }
    }
    uint32_t r = flags & f;
    flags &= ~f;
    return r;
}
void mock_disable(void)
{
    enabled = 0;
}
void mock_reset(void)
{
    ++reset_count;
    buffer = NULL;
    length = 0;
}
void HAL_NVIC_DisableIRQ(int n)
{
    (void)n;
    enabled = 0;
}
void HAL_NVIC_EnableIRQ(int n)
{
    (void)n;
    enabled = 1;
}
void HAL_NVIC_ClearPendingIRQ(int n)
{
    (void)n;
}
void HAL_NVIC_SetPriority(int n, unsigned p, unsigned sub)
{
    (void)n;
    assert(p == 5 && sub == 0);
}
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h)
{
    (void)h;
    assert(!enabled);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h)
{
    (void)h;
    return init_fail ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef *h, unsigned v)
{
    (void)h;
    (void)v;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef *h, unsigned v)
{
    (void)h;
    assert(v == 0);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *h, uint16_t a, uint16_t r, uint16_t size,
                                      uint8_t *b, uint16_t n)
{
    assert(enabled);
    assert(h == &hi2c1);
    assert(a == 0xD6);
    assert(r == 0x28);
    assert(size == 1);
    h->error = 0;
    if (scenario == 4)
        return HAL_BUSY;
    buffer = b;
    length = n;
    if (scenario == 1)
        complete();
    return HAL_OK;
}
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *h)
{
    return h->error;
}
void HAL_I2C_EV_IRQHandler(I2C_HandleTypeDef *h)
{
    (void)h;
}
void HAL_I2C_ER_IRQHandler(I2C_HandleTypeDef *h)
{
    (void)h;
}
int main(void)
{
    uint8_t out[6];
    memset(out, 0x11, sizeof(out));
    I2CA_Stats st;
    assert(I2CA_Enable() == HAL_OK);
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_OK && out[0] == 0x5A);
    scenario = 1;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_OK); /* completion before wait */
    current = (void *)2;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_ERROR);
    current = (void *)1;
    assert(I2CA_Read(0xD6, 0x28, out, 7) == HAL_ERROR);
    scenario = 2;
    memset(out, 0x33, 6);
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_ERROR);
    assert(out[0] == 0x33 && !enabled && reset_count == 1);
    HAL_I2C_MemRxCpltCallback(&hi2c1); /* late callback in offline state must not wake next read */
    assert(flags == 0);
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_BUSY);
    tick += 250;
    scenario = 0;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_OK);
    scenario = 3;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_TIMEOUT);
    assert(buffer == NULL && !enabled);
    tick += 250;
    init_fail = 1;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_ERROR);
    assert(!enabled);
    tick += 250;
    init_fail = 0;
    scenario = 0;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_OK);
    scenario = 4;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_BUSY);
    tick += 250;
    scenario = 0;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_OK);
    I2CA_GetStats(&st);
    assert(st.errors == 1 && st.timeouts == 1 && st.start_failures == 1);
    assert(st.unexpected_callbacks == 1 && st.recovery_failures == 1 && st.recoveries == 3);
    assert(st.started == 7 && st.completed == 5 && st.state == I2CA_IDLE && wait_count == 7);
    /* Backoff arithmetic is valid across the uint32 millisecond tick rollover. */
    tick = UINT32_MAX - 100;
    scenario = 3;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_TIMEOUT);
    tick += 249;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_BUSY);
    tick++;
    scenario = 0;
    assert(I2CA_Read(0xD6, 0x28, out, 6) == HAL_OK);
    puts(
        "PASS: completion before/during wait, error, timeout, cancellation, backoff, recovery failure, late callback, ownership, buffer bounds, tick wrap");
}
