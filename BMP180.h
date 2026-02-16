/*
 * BMP180.h
 *
 *  Created on: Jan 17, 2026
 *      Author: H
 */

#ifndef BMP180_H
#define BMP180_H

#include "stm32f3xx_hal.h"
#include <stdint.h>

typedef struct {
    float temperature_c;
    float pressure_pa;
    float altitude_m;
} BMP180_Data_t;

HAL_StatusTypeDef BMP180_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef BMP180_Read(BMP180_Data_t *out, float sea_level_pa);

#endif
