/*
 * system.c
 * Configuracion del reloj (HSI 16 MHz, sin PLL) y trampa de errores
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h"
#include "system.h"

/* Reloj a 16 MHz con el HSI, sin PLL y sin dividir los buses, los timers y
 * la UART calculan sus tiempos partiendo de este valor */
void SystemClock_Config(void)
{
	RCC_OscInitTypeDef osc = {0};
	RCC_ClkInitTypeDef clk = {0};

	//Encendiendo el HSI (16 MHz), el PLL queda apagado
	osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
	osc.HSIState            = RCC_HSI_ON;
	osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	osc.PLL.PLLState        = RCC_PLL_NONE;
	/* Si la configuracion falla, vamos a Error_Handler(). &osc es la
	 * direccion de la estructura con la configuracion del oscilador */
	if (HAL_RCC_OscConfig(&osc) != HAL_OK)
	{
		Error_Handler();
	}

	//Eligiendo el HSI como reloj del sistema y dejando los buses sin dividir
	clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
	                     RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
	clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
	clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
	clk.APB1CLKDivider = RCC_HCLK_DIV1;
	clk.APB2CLKDivider = RCC_HCLK_DIV1;

	/* 0 estados de espera en la flash, alcanza a 16 MHz. Si la configuracion
	 * falla, vamos a Error_Handler(). &clk es la direccion de la estructura
	 * con la configuracion de los relojes */
	if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK)
	{
		Error_Handler();
	}
}

//Apaga las interrupciones y se queda en un lazo infinito
void Error_Handler(void)
{
	__disable_irq();
	while (1)
	{
		//Quedandose aqui, con el depurador se ve donde quedo
	}
}
