/*
 * sensors.h
 *
 *  Created on: Jan 17, 2026
 *      Author: H
 */

#ifndef SENSORS_H
#define SENSORS_H

#include "stm32f3xx_hal.h"
#include <stdint.h>

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;

    float alt_m;         // filtered relative altitude (meters)
    float pressure_pa;   // Pa
    float temp_c;        // °C

    uint8_t alt_valid;   // 1=OK, 0=FAIL
} Sensors_Out_t;

/**
 * @brief  Initialize MPU6050 + BMP180, do gyro bias calibration and pressure reference (p0) calibration.
 * @param  hi2c: pointer to I2C handle used for both sensors (I2C1 in your project)
 * @return HAL_OK if init succeeded; HAL_ERROR otherwise
 */
HAL_StatusTypeDef Sensors_Init(I2C_HandleTypeDef *hi2c);

/**
 * @brief  Read sensors once, update roll/pitch/yaw and altitude filter states.
 *         Call at your loop rate (e.g., 10 Hz with HAL_Delay(100)).
 * @return HAL_OK if update ran (MPU/BMP failures are handled internally via flags)
 */
HAL_StatusTypeDef Sensors_Update(void);

/**
 * @brief  Get the latest computed outputs (copy out).
 */
void Sensors_Get(Sensors_Out_t *out);

#endif
