/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : telemetry.c
  * @brief          : Startup diagnostic output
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
#include "telemetry.h"
#include "main.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
extern UART_HandleTypeDef huart2;

void dbg_printf(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    HAL_UART_Transmit(&huart2, (uint8_t *)buf, strlen(buf), 100U);
}
