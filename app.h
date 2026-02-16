#ifndef APP_H
#define APP_H

#include "stm32f3xx_hal.h"

void App_Init(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart);
void App_Loop(void);

#endif
