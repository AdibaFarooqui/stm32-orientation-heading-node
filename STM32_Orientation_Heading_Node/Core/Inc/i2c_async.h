#ifndef I2C_ASYNC_H
#define I2C_ASYNC_H
#include "main.h"
#include <stdint.h>
typedef enum
{
    I2CA_IDLE = 0,
    I2CA_ACTIVE = 1,
    I2CA_DONE = 2,
    I2CA_ERROR = 3,
    I2CA_OFFLINE = 4
} I2CA_State;
typedef struct
{
    uint32_t started, completed, errors, timeouts, start_failures;
    uint32_t recoveries, recovery_failures, unexpected_callbacks, backoffs;
    uint32_t last_error, state;
} I2CA_Stats;
/* Call once from the sole sensor task AFTER blocking startup configuration.
 * Runtime API sleeps the caller; it does not busy-poll peripheral flags.
 * Only this owner may call Read. No DMA, no concurrent bus clients. */
HAL_StatusTypeDef I2CA_Enable(void);
HAL_StatusTypeDef I2CA_Read(uint16_t address, uint8_t reg, uint8_t *out, uint16_t len);
void I2CA_GetStats(I2CA_Stats *out);
#endif
