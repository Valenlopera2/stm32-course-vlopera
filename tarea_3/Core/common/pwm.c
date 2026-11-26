/*
 * pwm.c
 * TIM3 canal 1 en PA6 (Arduino D12), 1 kHz, ciclo de trabajo de 0 a 100 %.
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h"
#include "pwm.h"
#include "system.h"

#define PWM_TICK_HZ      1000000U /* el contador corre a 1 MHz: 1 tick = 1 us */
#define PWM_PERIOD_TICKS 1000U    /* 1000 ticks = 1 ms = 1 kHz */

static TIM_HandleTypeDef htim_pwm; /* static: solo este archivo puede tocarlo */
static bool pwm_started = false;
static uint32_t pwm_duty = 0U;

static uint32_t pwm_TimerClockHz(void);

/* Configura TIM3 canal 1 como salida PWM de 1 kHz en PA6 y la arranca en 0 %.
 * Mismo orden de siempre: relojes, pin, timer, canal, arranque. */
void pwm_Init(void)
{
	GPIO_InitTypeDef gpio = {0};
	TIM_OC_InitTypeDef channel = {0};

	/* 1. Relojes: GPIOA para el pin, TIM3 para el timer */
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_TIM3_CLK_ENABLE();

	/* 2. Pin: PA6 entregado al canal 1 de TIM3 con AF2 */
	gpio.Pin       = GPIO_PIN_6;
	gpio.Mode      = GPIO_MODE_AF_PP;
	gpio.Pull      = GPIO_NOPULL;
	gpio.Speed     = GPIO_SPEED_FREQ_LOW;
	gpio.Alternate = GPIO_AF2_TIM3;
	HAL_GPIO_Init(GPIOA, &gpio);

	/* 3. Base de tiempo: cuenta a 1 MHz hasta 999, asi un periodo dura 1 ms */
	htim_pwm.Instance               = TIM3;
	htim_pwm.Init.Prescaler         = (pwm_TimerClockHz() / PWM_TICK_HZ) - 1U;
	htim_pwm.Init.CounterMode       = TIM_COUNTERMODE_UP;
	htim_pwm.Init.Period            = PWM_PERIOD_TICKS - 1U;
	htim_pwm.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
	htim_pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_PWM_Init(&htim_pwm) != HAL_OK)
	{
		Error_Handler();
	}

	/* 4. Canal 1: salida en alto mientras el contador este por debajo del valor de comparacion */
	channel.OCMode     = TIM_OCMODE_PWM1;
	channel.Pulse      = 0U; /* arrancando en 0 % */
	channel.OCPolarity = TIM_OCPOLARITY_HIGH;
	channel.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim_pwm, &channel, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}

	/* 5. Arranque: no hace falta interrupcion, el timer maneja el pin solo */
	if (HAL_TIM_PWM_Start(&htim_pwm, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
	pwm_started = true;
}

/* Cambia el ciclo de trabajo. Devuelve false si el valor esta fuera de rango o si
 * la salida nunca se arranco (pwm_Init() no se llamo en esta aplicacion). */
bool pwm_SetDuty(uint32_t percent)
{
	if ((!pwm_started) || (percent > 100U))
	{
		return false;
	}
	pwm_duty = percent;
	__HAL_TIM_SET_COMPARE(&htim_pwm, TIM_CHANNEL_1, percent * (PWM_PERIOD_TICKS / 100U));
	return true;
}

/* Devuelve el ultimo ciclo de trabajo programado, en porcentaje */
uint32_t pwm_GetDuty(void)
{
	return pwm_duty;
}

/* TIM3 esta en APB1: su reloj es PCLK1, o 2 x PCLK1 si el divisor de APB1 no es 1 */
static uint32_t pwm_TimerClockHz(void)
{
	uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

	if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1)
	{
		return pclk1;
	}
	return 2U * pclk1;
}
