/*
 * system.c
 * Configuracion del reloj (HSI 16 MHz, sin PLL) y trampa de errores
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h"
#include "system.h"

/* HSI a 16 MHz, sin PLL, todos los divisores de bus en 1 */
void SystemClock_Config(void)
{
	RCC_OscInitTypeDef osc = {0};
	RCC_ClkInitTypeDef clk = {0};

	/* Encendiendo el oscilador interno HSI */
	osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
	osc.HSIState            = RCC_HSI_ON;
	osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	osc.PLL.PLLState        = RCC_PLL_NONE;
	if (HAL_RCC_OscConfig(&osc) != HAL_OK)
	{
		Error_Handler();
	}

	/* Eligiendo HSI como SYSCLK y dejando los buses sin dividir */
	clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
	                     RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
	clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
	clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
	clk.APB1CLKDivider = RCC_HCLK_DIV1;
	clk.APB2CLKDivider = RCC_HCLK_DIV1;

	/* Cero estados de espera: correcto a 16 MHz */
	if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK)
	{
		Error_Handler();
	}
}

/* Si un HAL_xxx_Init falla se llega aqui: el heartbeat se congela (CPU atascada) */
void Error_Handler(void)
{
	__disable_irq();
	while (1)
	{
		/* Quedandose aqui; el depurador muestra donde quedo */
	}
}
