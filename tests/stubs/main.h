#pragma once
#include <stdint.h>
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
typedef enum {GPIO_PIN_RESET,GPIO_PIN_SET} GPIO_PinState;
#define HAL_GPIO_ReadPin(port,pin) GPIO_PIN_SET
#define HAL_GPIO_WritePin(port,pin,value) ((void)(value))
