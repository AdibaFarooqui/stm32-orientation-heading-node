#ifndef SENSOR_IO_H
#define SENSOR_IO_H
#include "main.h"
HAL_StatusTypeDef lsm6ds0_init_accel_only(void);
HAL_StatusTypeDef lsm6ds0_enable_gyro_combo(void);
HAL_StatusTypeDef lsm6ds0_read_accel_raw(int16_t *ax, int16_t *ay, int16_t *az);
HAL_StatusTypeDef lsm6ds0_read_gyro_raw(int16_t *gx, int16_t *gy, int16_t *gz);
HAL_StatusTypeDef lis3mdl_init(void);
HAL_StatusTypeDef lis3mdl_read_raw(int16_t *mx, int16_t *my, int16_t *mz, uint8_t *fresh);
void SensorIO_SetRuntimeTimeout(void);
uint8_t SensorIO_Address7bit(void);
HAL_StatusTypeDef SensorIO_ReadImuStatus(uint8_t *status);
HAL_StatusTypeDef SensorIO_EnableGyroIRQ(void);
HAL_StatusTypeDef SensorIO_EnableAsync(void);
#endif
