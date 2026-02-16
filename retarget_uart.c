/* File: Core/Src/retarget_uart.c
 *
 * printf() retarget to a selected UART (STM32 HAL).
 * Safe, Cube-friendly, and works with newlib-nano.
 */

#include "retarget_uart.h"
#include "stm32f3xx_hal.h"
#include <stdint.h>

static UART_HandleTypeDef *s_uart = NULL;

/* Edit: Core/Src/retarget_uart.c
 * Call once after MX_USARTx_UART_Init()
 */
void Retarget_UART_Init(UART_HandleTypeDef *huart)
{
    s_uart = huart;
}

/* newlib hook used by printf / puts */
int _write(int file, char *ptr, int len)
{
    (void)file;

    if (s_uart == NULL) return 0;
    if (ptr == NULL)    return 0;
    if (len <= 0)       return 0;

    /* HAL expects uint16_t length */
    if (len > 0xFFFF) len = 0xFFFF;

    /* Blocking transmit (simple + reliable for debug prints) */
    if (HAL_UART_Transmit(s_uart, (uint8_t*)ptr, (uint16_t)len, HAL_MAX_DELAY) != HAL_OK)
    {
        /* If UART is busy/error, drop data instead of hanging */
        return 0;
    }

    return len;
}
