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
	HAL_Init(); //Iniciando el SysTick 1 ms para medir tiempo
	//Reloj HSI a 16 MHz, sin PLL: de el dependen la UART y los timers
	SystemClock_Config();
	/* LD2 cambia cada 250 ms con TIM2, muestra que el sistema sigue
	 * funcionando aunque falle la UART */
	heartbeat_Init(250U);

	app_Init(); //Se llama una vez, ya con el reloj y el heartbeat funcionando

	/* Inicia el ciclo, llamando a la app una y otra vez, el main siempre es
	 * igual, cambia el app_Loop() en cada etapa */
	while (1)
	{
		app_Loop();
	}
}
