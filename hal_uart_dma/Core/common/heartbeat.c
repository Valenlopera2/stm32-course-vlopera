/*
 * heartbeat.c
 * El LED LD2 (PA5) cambia de estado en cada interrupcion del TIM2.
 * Si LD2 deja de parpadear, la CPU esta atascada.
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h"
#include "heartbeat.h"
#include "system.h"

#define HB_TIM      TIM2
#define HB_TICK_HZ  10000U /* el contador corre a 10 kHz: 1 tick = 0,1 ms */
#define HB_LED_PORT GPIOA
#define HB_LED_PIN  GPIO_PIN_5 /* LD2 */

/* static: solo este archivo puede tocarlos */
static TIM_HandleTypeDef htim_hb;
static volatile uint32_t hb_period_ms;

static uint32_t hb_TimerClockHz(void);

/* TIM2 esta en APB1: su reloj es PCLK1, o 2 x PCLK1 si el divisor de APB1 no es 1 */
static uint32_t hb_TimerClockHz(void)
{
	uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

	if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1)
	{
		return pclk1;
	}
	return 2U * pclk1;
}

void heartbeat_Init(uint32_t toggle_ms)
{
	GPIO_InitTypeDef gpio = {0};

	/* Habilitando el reloj de GPIOA (LED) y de TIM2 */
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_TIM2_CLK_ENABLE();

	/* PA5 como salida push-pull */
	gpio.Pin   = HB_LED_PIN;
	gpio.Mode  = GPIO_MODE_OUTPUT_PP;
	gpio.Pull  = GPIO_NOPULL;
	gpio.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(HB_LED_PORT, &gpio);

	/* Validando el periodo pedido: si no sirve, usando 250 ms */
	if ((toggle_ms < HEARTBEAT_MIN_MS) || (toggle_ms > HEARTBEAT_MAX_MS))
	{
		toggle_ms = 250U;
	}
	hb_period_ms = toggle_ms;

	/* Contador a 10 kHz; el periodo (ARR) cuenta toggle_ms x 10 ticks */
	htim_hb.Instance               = HB_TIM;
	htim_hb.Init.Prescaler         = (hb_TimerClockHz() / HB_TICK_HZ) - 1U;
	htim_hb.Init.CounterMode       = TIM_COUNTERMODE_UP;
	htim_hb.Init.Period            = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U;
	htim_hb.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
	htim_hb.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim_hb) != HAL_OK)
	{
		Error_Handler();
	}

	/* NVIC: TIM2 con prioridad 3 (la menos urgente, por debajo de la UART) */
	HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0);
	HAL_NVIC_EnableIRQ(TIM2_IRQn);

	if (HAL_TIM_Base_Start_IT(&htim_hb) != HAL_OK)
	{
		Error_Handler();
	}
}

/* Cambia el periodo en caliente; devuelve false si esta fuera de rango */
bool heartbeat_SetPeriod(uint32_t toggle_ms)
{
	uint32_t arr;

	if ((toggle_ms < HEARTBEAT_MIN_MS) || (toggle_ms > HEARTBEAT_MAX_MS))
	{
		return false;
	}

	arr = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U;
	hb_period_ms = toggle_ms;
	__HAL_TIM_SET_AUTORELOAD(&htim_hb, arr);

	/* Si el contador ya paso el nuevo ARR, reiniciandolo para no esperar un desborde */
	if (__HAL_TIM_GET_COUNTER(&htim_hb) > arr)
	{
		__HAL_TIM_SET_COUNTER(&htim_hb, 0U);
	}
	return true;
}

uint32_t heartbeat_GetPeriod(void)
{
	return hb_period_ms;
}

/* Vector de interrupcion del TIM2: el nombre viene de la tabla del startup */
void TIM2_IRQHandler(void)
{
	HAL_TIM_IRQHandler(&htim_hb);
}

/* La HAL la llama en cada update event de cualquier timer */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == HB_TIM)
	{
		HAL_GPIO_TogglePin(HB_LED_PORT, HB_LED_PIN);
	}
}
