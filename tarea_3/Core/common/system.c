/*
 * system.c
 * Configuracion del reloj (HSI 16 MHz, sin PLL) y trampa de errores
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, timers, interrupciones)
#include "system.h"        //Error_Handler(), por si algo falla

/* Reloj a 16 MHz con el HSI, sin PLL y sin dividir los buses, los timers y
 * la UART calculan sus tiempos partiendo de este valor */
void SystemClock_Config(void)
{
	RCC_OscInitTypeDef osc = {0}; //Estructura con la configuracion del oscilador, en 0 para no dejar basura
	RCC_ClkInitTypeDef clk = {0}; //Estructura con la configuracion de los relojes de los buses, tambien en 0

	osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;     //Se configura el HSI (interno, 16 MHz), no el externo
	osc.HSIState            = RCC_HSI_ON;                 //Encendiendo el HSI
	osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT; //Calibracion de fabrica, se deja la de por defecto
	osc.PLL.PLLState        = RCC_PLL_NONE;               //PLL apagado, la frecuencia se queda en 16 MHz
	/* Si falla, vamos a Error_Handler() porque sin reloj bueno no se puede seguir */
	if (HAL_RCC_OscConfig(&osc) != HAL_OK) //Aplica la config, &osc es la direccion de la estructura
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}

	clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | //Relojes: sistema, AHB y APB
	                     RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
	clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI; //Se decide que el reloj del sistema (SYSCLK) sea el HSI
	clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;      //Bus AHB sin dividir: 16 MHz
	clk.APB1CLKDivider = RCC_HCLK_DIV1;        //Bus APB1 sin dividir (TIM2, TIM3 y USART2 cuelgan de el): 16 MHz
	clk.APB2CLKDivider = RCC_HCLK_DIV1;        //Bus APB2 sin dividir: 16 MHz

	/* 0 estados de espera en la flash, alcanza a 16 MHz (a mas frecuencia habria que subirlos). Si falla,
	 * vamos a Error_Handler() */
	if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK) //Aplica la config, &clk es la direccion de la estructura
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
}

//Apaga las interrupciones y se queda en un lazo infinito
void Error_Handler(void)
{
	__disable_irq(); //Apagando todas las interrupciones, asi el heartbeat tambien se congela
	while (1)        //Lazo infinito: de aqui ya no sale, es la senal de que algo fallo
	{
		//Quedandose aqui, con el depurador se ve donde quedo
	}
}
