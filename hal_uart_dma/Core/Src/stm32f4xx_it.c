/*
 * stm32f4xx_it.c
 * Rutinas de interrupcion comunes. Los vectores de TIM2 (heartbeat) y los
 * de UART/DMA (etapas siguientes) viven en el modulo que es dueno del periferico.
 */

#include "stm32f4xx_hal.h"

/* SysTick: la HAL lo necesita para HAL_Delay() y los timeouts */
void SysTick_Handler(void)
{
	HAL_IncTick();
}
