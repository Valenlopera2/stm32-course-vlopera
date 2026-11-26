/*
 * main.c
 * main() fijo: arranque comun a todas las etapas y luego la aplicacion
 * elegida con la variable APP de CMake (app_Init / app_Loop).
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h"
#include "app.h"
#include "heartbeat.h"
#include "system.h"

int main(void)
{
	HAL_Init();            /* SysTick, prioridades del NVIC, cache */
	SystemClock_Config();  /* HSI a 16 MHz */
	heartbeat_Init(250U);  /* LD2 cambia cada 250 ms (TIM2) */

	app_Init();

	while (1)
	{
		app_Loop();
	}
}
