/*
 * sensors.c
 *
 *  Created on: Jan 17, 2026
 *      Author: H
 */
#include "sensors.h"
#include "BMP180.h"
#include <math.h>
#include <string.h>

/* ===================== MPU6050 defines ===================== */
#define MPU6050_ADDR      (0x68u << 1)
#define MPU6050_REG_PWR   0x6B
#define MPU6050_REG_GYRO  0x1B
#define MPU6050_REG_ACCEL 0x1C
#define MPU6050_REG_DATA  0x3B

/* ===================== Tuning knobs ===================== */
#define GYRO_CAL_SAMPLES   500
#define P0_CAL_SAMPLES     25
#define P0_CAL_DELAY_MS    50

// Complementary filter
#define COMP_ALPHA         0.98f
#define DEG_PER_RAD        57.29578f

// Altitude spike clamp (meters per update)
#define ALT_STEP_CLAMP_M   0.30f

// Altitude smoothing (faster than your strong filter; adjust if needed)
#define ALT_ALPHA1         0.12f
#define ALT_ALPHA2         0.08f

/* ===================== Module state ===================== */
static I2C_HandleTypeDef *s_hi2c = NULL;

static float s_roll = 0.0f, s_pitch = 0.0f, s_yaw = 0.0f;
static float s_gx_bias = 0.0f, s_gy_bias = 0.0f, s_gz_bias = 0.0f;

static float s_alt_f1 = 0.0f;
static float s_alt_f2 = 0.0f;
static uint8_t s_alt_f_init = 0;

static float s_p0 = 0.0f;
static float s_alt_offset_m = 0.0f;
static uint8_t s_alt_valid = 0;

static uint32_t s_last_mpu_ms = 0;
static float s_alt_prev = 0.0f;

static BMP180_Data_t s_bmp;

/* ===================== Local helpers ===================== */
static HAL_StatusTypeDef MPU6050_Config(void)
{
    uint8_t data;

    // Wake up
    data = 0x00;
    if (HAL_I2C_Mem_Write(s_hi2c, MPU6050_ADDR, MPU6050_REG_PWR, 1, &data, 1, 100) != HAL_OK) return HAL_ERROR;

    // Gyro full scale ±250 dps
    data = 0x00;
    if (HAL_I2C_Mem_Write(s_hi2c, MPU6050_ADDR, MPU6050_REG_GYRO, 1, &data, 1, 100) != HAL_OK) return HAL_ERROR;

    // Accel full scale ±2g
    data = 0x00;
    if (HAL_I2C_Mem_Write(s_hi2c, MPU6050_ADDR, MPU6050_REG_ACCEL, 1, &data, 1, 100) != HAL_OK) return HAL_ERROR;

    return HAL_OK;
}

static void Gyro_Calibrate(void)
{
    int32_t gx_sum = 0, gy_sum = 0, gz_sum = 0;
    uint8_t buf[14];

    for (int i = 0; i < GYRO_CAL_SAMPLES; i++)
    {
        if (HAL_I2C_Mem_Read(s_hi2c, MPU6050_ADDR, MPU6050_REG_DATA, 1, buf, 14, 100) == HAL_OK)
        {
            int16_t gx = (int16_t)((buf[8]  << 8) | buf[9]);
            int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
            int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);

            gx_sum += gx;
            gy_sum += gy;
            gz_sum += gz;
        }
        HAL_Delay(2);
    }

    s_gx_bias = (gx_sum / (float)GYRO_CAL_SAMPLES) / 131.0f;
    s_gy_bias = (gy_sum / (float)GYRO_CAL_SAMPLES) / 131.0f;
    s_gz_bias = (gz_sum / (float)GYRO_CAL_SAMPLES) / 131.0f;
}

static void BMP180_CalibrateP0(void)
{
    float p_sum = 0.0f;
    int ok = 0;

    for (int i = 0; i < P0_CAL_SAMPLES; i++)
    {
        if (BMP180_Read(&s_bmp, 101325.0f) == HAL_OK)
        {
            p_sum += s_bmp.pressure_pa;
            ok++;
        }
        HAL_Delay(P0_CAL_DELAY_MS);
    }

    if (ok >= 10)
    {
        s_p0 = p_sum / (float)ok;

        // Force altitude to start at 0.00m by measuring the initial offset
        s_alt_offset_m = 0.0f;
        if (s_bmp.pressure_pa > 0.0f)
        {
            float alt0 = 44330.0f * (1.0f - powf(s_bmp.pressure_pa / s_p0, 0.19029495f));
            s_alt_offset_m = alt0;
        }

        s_alt_f_init = 0;
        s_alt_prev = 0.0f;
        s_alt_valid = 1;
    }
    else
    {
        s_p0 = 0.0f;
        s_alt_valid = 0;
    }
}

/* ===================== Public API ===================== */
HAL_StatusTypeDef Sensors_Init(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL) return HAL_ERROR;
    s_hi2c = hi2c;

    // Reset state
    s_roll = s_pitch = s_yaw = 0.0f;
    s_gx_bias = s_gy_bias = s_gz_bias = 0.0f;
    s_alt_f1 = s_alt_f2 = 0.0f;
    s_alt_f_init = 0;
    s_p0 = 0.0f;
    s_alt_offset_m = 0.0f;
    s_alt_valid = 0;
    s_last_mpu_ms = 0;
    s_alt_prev = 0.0f;
    memset(&s_bmp, 0, sizeof(s_bmp));

    if (MPU6050_Config() != HAL_OK) return HAL_ERROR;
    Gyro_Calibrate();

    if (BMP180_Init(s_hi2c) != HAL_OK)
    {
        // MPU still works; altitude will be invalid
        s_alt_valid = 0;
        return HAL_OK;
    }

    BMP180_CalibrateP0();
    return HAL_OK;
}

HAL_StatusTypeDef Sensors_Update(void)
{
    if (s_hi2c == NULL) return HAL_ERROR;

    /* --------------------- MPU6050 read --------------------- */
    uint8_t buf[14];
    HAL_StatusTypeDef ret_mpu = HAL_I2C_Mem_Read(s_hi2c, MPU6050_ADDR, MPU6050_REG_DATA, 1, buf, 14, 100);

    if (ret_mpu == HAL_OK)
    {
        int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
        int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
        int16_t az = (int16_t)((buf[4] << 8) | buf[5]);

        int16_t gx = (int16_t)((buf[8]  << 8) | buf[9]);
        int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
        int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);

        uint32_t now = HAL_GetTick();
        if (s_last_mpu_ms == 0) s_last_mpu_ms = now;
        float dt = (now - s_last_mpu_ms) / 1000.0f;
        s_last_mpu_ms = now;

        float ax_g = ax / 16384.0f;
        float ay_g = ay / 16384.0f;
        float az_g = az / 16384.0f;

        float gx_dps = (gx / 131.0f) - s_gx_bias;
        float gy_dps = (gy / 131.0f) - s_gy_bias;
        float gz_dps = (gz / 131.0f) - s_gz_bias;

        float roll_acc  = atan2f(ay_g, az_g) * DEG_PER_RAD;
        float pitch_acc = atan2f(-ax_g, sqrtf(ay_g*ay_g + az_g*az_g)) * DEG_PER_RAD;

        s_roll  = COMP_ALPHA * (s_roll  + gx_dps * dt) + (1.0f - COMP_ALPHA) * roll_acc;
        s_pitch = COMP_ALPHA * (s_pitch + gy_dps * dt) + (1.0f - COMP_ALPHA) * pitch_acc;
        s_yaw  += gz_dps * dt;

        if (s_yaw > 180.0f)  s_yaw -= 360.0f;
        if (s_yaw < -180.0f) s_yaw += 360.0f;
    }

    /* --------------------- BMP180 read --------------------- */
    HAL_StatusTypeDef ret_bmp = BMP180_Read(&s_bmp, 101325.0f);

    if (ret_bmp == HAL_OK && s_p0 > 0.0f)
    {
        s_alt_valid = 1;

        float alt_rel = 44330.0f * (1.0f - powf(s_bmp.pressure_pa / s_p0, 0.19029495f));
        alt_rel -= s_alt_offset_m; // start at ~0.00 m

        // Clamp spikes
        float step = alt_rel - s_alt_prev;
        if (step >  ALT_STEP_CLAMP_M) alt_rel = s_alt_prev + ALT_STEP_CLAMP_M;
        if (step < -ALT_STEP_CLAMP_M) alt_rel = s_alt_prev - ALT_STEP_CLAMP_M;
        s_alt_prev = alt_rel;

        // Two-stage EMA
        if (!s_alt_f_init)
        {
            s_alt_f1 = alt_rel;
            s_alt_f2 = alt_rel;
            s_alt_f_init = 1;
        }
        else
        {
            s_alt_f1 += ALT_ALPHA1 * (alt_rel - s_alt_f1);
            s_alt_f2 += ALT_ALPHA2 * (s_alt_f1 - s_alt_f2);
        }
    }
    else
    {
        s_alt_valid = 0;
        // keep last s_alt_f2 value, but validity tells the RC/LCD it is invalid
    }

    return HAL_OK;
}

void Sensors_Get(Sensors_Out_t *out)
{
    if (!out) return;

    out->roll_deg = s_roll;
    out->pitch_deg = s_pitch;
    out->yaw_deg = s_yaw;

    out->alt_m = s_alt_f2;
    out->pressure_pa = s_bmp.pressure_pa;
    out->temp_c = s_bmp.temperature_c;

    out->alt_valid = s_alt_valid;
}


