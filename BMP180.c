/*
 * BMP180.c
 *
 *  Created on: Jan 17, 2026
 *      Author: H
 */
#include "BMP180.h"
#include <math.h>

#define BMP180_ADDR      (0x77 << 1)
#define REG_CALIB_START  0xAA
#define REG_CONTROL      0xF4
#define REG_RESULT       0xF6

#define CMD_TEMP         0x2E
#define CMD_PRESSURE     0x34

// Oversampling: 0..3 (0 = fastest, 3 = best resolution)
#define OSS  2

static I2C_HandleTypeDef *s_hi2c = NULL;

// Calibration coefficients (from EEPROM)
static int16_t  AC1, AC2, AC3, B1, B2, MB, MC, MD;
static uint16_t AC4, AC5, AC6;

static HAL_StatusTypeDef rd16s(uint8_t reg, int16_t *val)
{
    uint8_t b[2];
    HAL_StatusTypeDef r = HAL_I2C_Mem_Read(s_hi2c, BMP180_ADDR, reg, 1, b, 2, 100);
    if (r != HAL_OK) return r;
    *val = (int16_t)((b[0] << 8) | b[1]);
    return HAL_OK;
}

static HAL_StatusTypeDef rd16u(uint8_t reg, uint16_t *val)
{
    uint8_t b[2];
    HAL_StatusTypeDef r = HAL_I2C_Mem_Read(s_hi2c, BMP180_ADDR, reg, 1, b, 2, 100);
    if (r != HAL_OK) return r;
    *val = (uint16_t)((b[0] << 8) | b[1]);
    return HAL_OK;
}

static HAL_StatusTypeDef read_ut(int32_t *UT)
{
    uint8_t cmd = CMD_TEMP;
    HAL_StatusTypeDef r = HAL_I2C_Mem_Write(s_hi2c, BMP180_ADDR, REG_CONTROL, 1, &cmd, 1, 100);
    if (r != HAL_OK) return r;

    HAL_Delay(5); // temp conversion time ~4.5ms

    uint8_t b[2];
    r = HAL_I2C_Mem_Read(s_hi2c, BMP180_ADDR, REG_RESULT, 1, b, 2, 100);
    if (r != HAL_OK) return r;

    *UT = (int32_t)((b[0] << 8) | b[1]);
    return HAL_OK;
}

static HAL_StatusTypeDef read_up(int32_t *UP)
{
    uint8_t cmd = (uint8_t)(CMD_PRESSURE + (OSS << 6));
    HAL_StatusTypeDef r = HAL_I2C_Mem_Write(s_hi2c, BMP180_ADDR, REG_CONTROL, 1, &cmd, 1, 100);
    if (r != HAL_OK) return r;

    // pressure conversion time depends on OSS
    if      (OSS == 0) HAL_Delay(5);
    else if (OSS == 1) HAL_Delay(8);
    else if (OSS == 2) HAL_Delay(14);
    else               HAL_Delay(26);

    uint8_t b[3];
    r = HAL_I2C_Mem_Read(s_hi2c, BMP180_ADDR, REG_RESULT, 1, b, 3, 100);
    if (r != HAL_OK) return r;

    int32_t raw = ((int32_t)b[0] << 16) | ((int32_t)b[1] << 8) | b[2];
    *UP = (raw >> (8 - OSS));
    return HAL_OK;
}

HAL_StatusTypeDef BMP180_Init(I2C_HandleTypeDef *hi2c)
{
    s_hi2c = hi2c;

    // Read calibration table
    if (rd16s(0xAA, &AC1) != HAL_OK) return HAL_ERROR;
    if (rd16s(0xAC, &AC2) != HAL_OK) return HAL_ERROR;
    if (rd16s(0xAE, &AC3) != HAL_OK) return HAL_ERROR;

    if (rd16u(0xB0, &AC4) != HAL_OK) return HAL_ERROR;
    if (rd16u(0xB2, &AC5) != HAL_OK) return HAL_ERROR;
    if (rd16u(0xB4, &AC6) != HAL_OK) return HAL_ERROR;

    if (rd16s(0xB6, &B1)  != HAL_OK) return HAL_ERROR;
    if (rd16s(0xB8, &B2)  != HAL_OK) return HAL_ERROR;
    if (rd16s(0xBA, &MB)  != HAL_OK) return HAL_ERROR;
    if (rd16s(0xBC, &MC)  != HAL_OK) return HAL_ERROR;
    if (rd16s(0xBE, &MD)  != HAL_OK) return HAL_ERROR;

    return HAL_OK;
}

HAL_StatusTypeDef BMP180_Read(BMP180_Data_t *out, float sea_level_pa)
{
    int32_t UT, UP;
    if (read_ut(&UT) != HAL_OK) return HAL_ERROR;
    if (read_up(&UP) != HAL_OK) return HAL_ERROR;

    // Fixed-point algorithm (datasheet)
    int32_t X1 = ((UT - (int32_t)AC6) * (int32_t)AC5) >> 15;
    int32_t X2 = ((int32_t)MC << 11) / (X1 + (int32_t)MD);
    int32_t B5 = X1 + X2;

    int32_t T = (B5 + 8) >> 4; // 0.1°C
    out->temperature_c = T / 10.0f;

    int32_t B6 = B5 - 4000;
    X1 = ((int32_t)B2 * ((B6 * B6) >> 12)) >> 11;
    X2 = ((int32_t)AC2 * B6) >> 11;
    int32_t X3 = X1 + X2;
    int32_t B3 = ((((int32_t)AC1 * 4 + X3) << OSS) + 2) >> 2;

    X1 = ((int32_t)AC3 * B6) >> 13;
    X2 = ((int32_t)B1 * ((B6 * B6) >> 12)) >> 16;
    X3 = ((X1 + X2) + 2) >> 2;
    uint32_t B4 = ((uint32_t)AC4 * (uint32_t)(X3 + 32768)) >> 15;

    uint32_t B7 = ((uint32_t)(UP - B3) * (uint32_t)(50000 >> OSS));

    int32_t p;
    if (B7 < 0x80000000) p = (int32_t)((B7 * 2) / B4);
    else                 p = (int32_t)((B7 / B4) * 2);

    X1 = (p >> 8) * (p >> 8);
    X1 = (X1 * 3038) >> 16;
    X2 = (-7357 * p) >> 16;
    p = p + ((X1 + X2 + 3791) >> 4);

    out->pressure_pa = (float)p;

    // Altitude from pressure (barometric formula)
    // altitude = 44330 * (1 - (p/p0)^(1/5.255))
    if (sea_level_pa <= 0.0f) sea_level_pa = 101325.0f;
    out->altitude_m = 44330.0f * (1.0f - powf(out->pressure_pa / sea_level_pa, 0.19029495f));

    return HAL_OK;
}


