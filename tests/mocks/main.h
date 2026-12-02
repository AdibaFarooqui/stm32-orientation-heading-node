#ifndef MOCK_MAIN_H
#define MOCK_MAIN_H
#include <stdint.h>
#include <stddef.h>
typedef enum
{
    HAL_OK = 0,
    HAL_ERROR = 1,
    HAL_BUSY = 2,
    HAL_TIMEOUT = 3
} HAL_StatusTypeDef;
typedef struct
{
    uint32_t error;
} I2C_HandleTypeDef;
#define I2C1_EV_IRQn 31
#define I2C1_ER_IRQn 32
#define I2C_MEMADD_SIZE_8BIT 1
#define I2C_ANALOGFILTER_ENABLE 0
void mock_disable(void);
void mock_reset(void);
#define __HAL_I2C_DISABLE(h) mock_disable()
#define __HAL_RCC_I2C1_FORCE_RESET() mock_reset()
#define __HAL_RCC_I2C1_RELEASE_RESET() ((void)0)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(v) ((void)(v))
void HAL_NVIC_DisableIRQ(int);
void HAL_NVIC_EnableIRQ(int);
void HAL_NVIC_ClearPendingIRQ(int);
void HAL_NVIC_SetPriority(int, unsigned, unsigned);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef *, unsigned);
HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef *, unsigned);
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *, uint16_t, uint16_t, uint16_t, uint8_t *,
                                      uint16_t);
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *);
void HAL_I2C_EV_IRQHandler(I2C_HandleTypeDef *);
void HAL_I2C_ER_IRQHandler(I2C_HandleTypeDef *);
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *);
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *);
#endif
