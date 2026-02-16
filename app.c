#include "app.h"
#include "sensors.h"
#include <stdio.h>

static I2C_HandleTypeDef  *s_hi2c  = NULL;
static UART_HandleTypeDef *s_huart = NULL;

static uint32_t s_last_print_ms = 0;

void App_Init(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart)
{
    s_hi2c  = hi2c;
    s_huart = huart;
    (void)s_huart; /* reserved for later */

    printf("Boot\r\n");

    if (Sensors_Init(s_hi2c) == HAL_OK) {
        printf("Sensors_Init OK\r\n");
    } else {
        printf("Sensors_Init FAIL\r\n");
    }

    s_last_print_ms = HAL_GetTick();
}

void App_Loop(void)
{
    Sensors_Out_t s;

    Sensors_Update();
    Sensors_Get(&s);

    uint32_t now = HAL_GetTick();
    if ((now - s_last_print_ms) >= 100u) /* 100 ms print rate */
    {
        s_last_print_ms = now;

        if (s.alt_valid) {
            printf("R=%6.2f P=%6.2f Y=%6.2f | Alt=%6.2f m | T=%4.1f C P=%7.0f Pa\r\n",
                   s.roll_deg, s.pitch_deg, s.yaw_deg,
                   s.alt_m, s.temp_c, s.pressure_pa);
        } else {
            printf("R=%6.2f P=%6.2f Y=%6.2f | Alt=FAIL\r\n",
                   s.roll_deg, s.pitch_deg, s.yaw_deg);
        }
    }
}
