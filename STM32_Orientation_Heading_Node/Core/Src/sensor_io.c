/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : sensor_io.c
  * @brief          : Sensor register access and configuration
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
#include "sensor_io.h"
#include "i2c_async.h"
#include "telemetry.h"
extern I2C_HandleTypeDef hi2c1;
static uint32_t io_timeout_ms = 100U;
static uint8_t async_runtime = 0U;
/* Startup reads use blocking HAL access; runtime reads use the asynchronous service. */
static HAL_StatusTypeDef read_memory(uint16_t address, uint8_t reg, uint8_t *data, uint16_t len)
{
    if (async_runtime)
        return I2CA_Read(address, reg, data, len);
    return HAL_I2C_Mem_Read(&hi2c1, address, reg, I2C_MEMADD_SIZE_8BIT, data, len, io_timeout_ms);
}
HAL_StatusTypeDef SensorIO_EnableAsync(void)
{
    HAL_StatusTypeDef result = I2CA_Enable();
    if (result == HAL_OK)
        async_runtime = 1U;
    return result;
}
/* Sole caller: sensor task. No runtime UART operations in read functions. */
#define LSM6DS0_ADDR_LOW (0x6A << 1) // HAL expects left-shifted 7-bit addr
#define LSM6DS0_ADDR_HIGH (0x6B << 1)

#define LSM6DS0_WHO_AM_I_REG 0x0F
#define LSM6DS0_WHO_AM_I_VAL 0x68

#define LSM6DS0_CTRL_REG1_G 0x10
#define LSM6DS0_CTRL_REG4 0x1E
#define LSM6DS0_CTRL_REG5_XL 0x1F
#define LSM6DS0_CTRL_REG6_XL 0x20
#define LSM6DS0_CTRL_REG8 0x22

#define LSM6DS0_OUT_X_L_G 0x18
#define LSM6DS0_OUT_X_L_XL 0x28

static uint16_t lsm6ds0_addr = 0;
static uint8_t gyro_enabled = 0;

static HAL_StatusTypeDef lsm6ds0_write_reg(uint16_t dev_addr, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, dev_addr, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, io_timeout_ms);
}

static HAL_StatusTypeDef lsm6ds0_read_reg(uint16_t dev_addr, uint8_t reg, uint8_t *value)
{
    return read_memory(dev_addr, reg, value, 1U);
}

static HAL_StatusTypeDef lsm6ds0_read_multi(uint16_t dev_addr, uint8_t start_reg, uint8_t *buf,
                                            uint16_t len)
{
    return read_memory(dev_addr, start_reg, buf, len);
}

static HAL_StatusTypeDef lsm6ds0_detect(uint16_t *found_addr)
{
    if (HAL_I2C_IsDeviceReady(&hi2c1, LSM6DS0_ADDR_LOW, 2, 100) == HAL_OK)
    {
        *found_addr = LSM6DS0_ADDR_LOW;
        return HAL_OK;
    }

    if (HAL_I2C_IsDeviceReady(&hi2c1, LSM6DS0_ADDR_HIGH, 2, 100) == HAL_OK)
    {
        *found_addr = LSM6DS0_ADDR_HIGH;
        return HAL_OK;
    }

    return HAL_ERROR;
}

HAL_StatusTypeDef lsm6ds0_init_accel_only(void)
{
    uint8_t who = 0;

    if (lsm6ds0_detect(&lsm6ds0_addr) != HAL_OK)
        return HAL_ERROR;

    if (lsm6ds0_read_reg(lsm6ds0_addr, LSM6DS0_WHO_AM_I_REG, &who) != HAL_OK)
        return HAL_ERROR;

    if (who != LSM6DS0_WHO_AM_I_VAL)
        return HAL_ERROR;

    if (lsm6ds0_write_reg(lsm6ds0_addr, 0x0CU, 0U) != HAL_OK)
        return HAL_ERROR;

    /* Enable block-data update and multi-byte address auto-increment.
       BDU = bit 6; IF_ADD_INC = bit 2. */
    if (lsm6ds0_write_reg(lsm6ds0_addr, LSM6DS0_CTRL_REG8, 0x44U) != HAL_OK)
    {
        dbg_printf("ERROR: LSM6DS0 CTRL_REG8 write failed\r\n");
        return HAL_ERROR;
    }

    /* Read back the register to verify the configuration. */
    uint8_t ctrl8_readback = 0;

    if (lsm6ds0_read_reg(lsm6ds0_addr, LSM6DS0_CTRL_REG8, &ctrl8_readback) != HAL_OK)
    {
        dbg_printf("ERROR: LSM6DS0 CTRL_REG8 readback failed\r\n");
        return HAL_ERROR;
    }

    if (ctrl8_readback != 0x44U)
    {
        dbg_printf("ERROR: LSM6DS0 CTRL_REG8 expected=0x44 actual=0x%02X\r\n",
                   (unsigned int)ctrl8_readback);
        return HAL_ERROR;
    }

    dbg_printf("LSM6DS0: BDU and auto-increment verified\r\n");

    /* Enable accel X/Y/Z axes explicitly */
    if (lsm6ds0_write_reg(lsm6ds0_addr, LSM6DS0_CTRL_REG5_XL, 0x38) != HAL_OK)
        return HAL_ERROR;

    /* Gyro OFF for first bring-up */
    if (lsm6ds0_write_reg(lsm6ds0_addr, LSM6DS0_CTRL_REG1_G, 0x00) != HAL_OK)
        return HAL_ERROR;

    /* Accel only: ODR = 119 Hz, FS = ±2 g, BW default */
    if (lsm6ds0_write_reg(lsm6ds0_addr, LSM6DS0_CTRL_REG6_XL, 0x60) != HAL_OK)
        return HAL_ERROR;

    gyro_enabled = 0;
    return HAL_OK;
}

HAL_StatusTypeDef lsm6ds0_enable_gyro_combo(void)
{
    /* Enable gyro X/Y/Z axes explicitly */
    if (lsm6ds0_write_reg(lsm6ds0_addr, LSM6DS0_CTRL_REG4, 0x38) != HAL_OK)
        return HAL_ERROR;

    /* In combo mode, CTRL_REG1_G provides the common ODR.
       Keep accel FS at ±2 g, BW default. */
    if (lsm6ds0_write_reg(lsm6ds0_addr, LSM6DS0_CTRL_REG6_XL, 0x00) != HAL_OK)
        return HAL_ERROR;

    /* Combo mode: ODR = 119 Hz, gyro FS = ±245 dps, BW default */
    if (lsm6ds0_write_reg(lsm6ds0_addr, LSM6DS0_CTRL_REG1_G, 0x60) != HAL_OK)
        return HAL_ERROR;

    gyro_enabled = 1;
    return HAL_OK;
}

HAL_StatusTypeDef lsm6ds0_read_accel_raw(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];

    if (lsm6ds0_read_multi(lsm6ds0_addr, LSM6DS0_OUT_X_L_XL, buf, 6) != HAL_OK)
        return HAL_ERROR;

    *ax = (int16_t)((buf[1] << 8) | buf[0]);
    *ay = (int16_t)((buf[3] << 8) | buf[2]);
    *az = (int16_t)((buf[5] << 8) | buf[4]);

    return HAL_OK;
}

HAL_StatusTypeDef lsm6ds0_read_gyro_raw(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];

    if (lsm6ds0_read_multi(lsm6ds0_addr, LSM6DS0_OUT_X_L_G, buf, 6) != HAL_OK)
        return HAL_ERROR;

    *gx = (int16_t)((buf[1] << 8) | buf[0]);
    *gy = (int16_t)((buf[3] << 8) | buf[2]);
    *gz = (int16_t)((buf[5] << 8) | buf[4]);

    return HAL_OK;
}

#define LIS3MDL_HAL_ADDR ((uint16_t)(0x1EU << 1))

HAL_StatusTypeDef lis3mdl_init(void)
{
    /* Register address, required value. Configure while powered down. */
    static const uint8_t settings[][2] = {
        {0x22, 0x03}, /* Power down */
        {0x20, 0x7C}, /* XY ultrahigh performance, 80 Hz */
        {0x21, 0x00}, /* +/-4 gauss */
        {0x23, 0x0C}, /* Z ultrahigh performance, little endian */
        {0x24, 0x40}, /* Block data update enabled */
        {0x22, 0x00}  /* Continuous conversion */
    };

    for (unsigned int i = 0; i < sizeof(settings) / sizeof(settings[0]); i++)
    {
        uint8_t value = settings[i][1];
        uint8_t readback = 0;

        HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c1, LIS3MDL_HAL_ADDR, settings[i][0],
                                                     I2C_MEMADD_SIZE_8BIT, &value, 1, 100U);

        if (status != HAL_OK)
        {
            dbg_printf("MAG write failed: register 0x%02X\r\n", (unsigned int)settings[i][0]);
            return status;
        }

        status = HAL_I2C_Mem_Read(&hi2c1, LIS3MDL_HAL_ADDR, settings[i][0], I2C_MEMADD_SIZE_8BIT,
                                  &readback, 1, 100U);

        if (status != HAL_OK)
        {
            dbg_printf("MAG readback failed: register 0x%02X\r\n", (unsigned int)settings[i][0]);
            return status;
        }

        if (readback != value)
        {
            dbg_printf("MAG config mismatch: reg=0x%02X expected=0x%02X"
                       " actual=0x%02X\r\n",
                       (unsigned int)settings[i][0], (unsigned int)value, (unsigned int)readback);
            return HAL_ERROR;
        }
    }

    return HAL_OK;
}

HAL_StatusTypeDef lis3mdl_read_raw(int16_t *mx, int16_t *my, int16_t *mz, uint8_t *fresh)
{
    uint8_t status_reg = 0;
    uint8_t data[6];

    *fresh = 0;

    HAL_StatusTypeDef status = read_memory(LIS3MDL_HAL_ADDR, 0x27U, &status_reg, 1U);

    if (status != HAL_OK)
        return status;

    /* Bit 3 indicates a new XYZ measurement is available. */
    if ((status_reg & 0x08U) == 0U)
        return HAL_OK;

    /* Bit 7 of the subaddress enables I2C address auto-increment. */
    status = read_memory(LIS3MDL_HAL_ADDR, (0x28U | 0x80U), data, 6U);

    if (status != HAL_OK)
        return status;

    *mx = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
    *my = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
    *mz = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));

    *fresh = 1;
    return HAL_OK;
}

void SensorIO_SetRuntimeTimeout(void)
{
    io_timeout_ms = 2U;
}
uint8_t SensorIO_Address7bit(void)
{
    return (uint8_t)(lsm6ds0_addr >> 1);
}
HAL_StatusTypeDef SensorIO_ReadImuStatus(uint8_t *status)
{
    return lsm6ds0_read_reg(lsm6ds0_addr, 0x17U, status);
}

/* LSM6DS0 (zero), INT_CTRL: gyro data-ready on INT1 only.
 * Accel status is inspected at each gyro event; freshness is reported separately. */
HAL_StatusTypeDef SensorIO_EnableGyroIRQ(void)
{
    uint8_t v = 0U;
    if (lsm6ds0_write_reg(lsm6ds0_addr, 0x0CU, 0x02U) != HAL_OK)
        return HAL_ERROR;
    if (lsm6ds0_read_reg(lsm6ds0_addr, 0x0CU, &v) != HAL_OK)
        return HAL_ERROR;
    return v == 0x02U ? HAL_OK : HAL_ERROR;
}
