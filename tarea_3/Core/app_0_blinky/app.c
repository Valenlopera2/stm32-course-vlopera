/*
 ******************************************************************************
 * ETAPA 0 - blinky. Valentina Lopera Urrego (Taller V, 2026-S2)
 *
 * DESCRIPCIÓN DEL SISTEMA
 * Punto de partida del proyecto. Todavía no hay UART: solo el latido del
 * sistema, para comprobar que el reloj, el heartbeat y el selector APP de
 * CMake funcionan.
 *
 * HARDWARE UTILIZADO
 * - Tarjeta Nucleo STM32F411RE, reloj interno HSI de 16 MHz.
 * - LED LD2 en PA5, cambia cada 250 ms con el TIM2.
 *
 * FUNCIONAMIENTO
 * app_Init() y app_Loop() están vacías. El heartbeat corre solo: el TIM2
 * interrumpe cada 250 ms y su callback cambia el LED. Si LD2 se congela, la
 * CPU está atascada (por ejemplo en Error_Handler).
 ******************************************************************************
 */

#include "app.h" //las funciones app_Init() y app_Loop() que llama el main

//Se llama una vez al arrancar
void app_Init(void)
{
	//Nada por ahora: en esta etapa todavia no hay nada que configurar
}

//Se llama una y otra vez desde el while(1) del main
void app_Loop(void)
{
	//Nada: el heartbeat corre desde la interrupcion del TIM2
}
