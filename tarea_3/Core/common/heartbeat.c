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
#define HB_TICK_HZ  10000U //El contador corre a 10 kHz: 1 tick = 0,1 ms
#define HB_LED_PORT GPIOA
#define HB_LED_PIN  GPIO_PIN_5 //LD2, el LED verde de la placa (PA5)

//Handle del TIM2: guarda su configuracion y su estado
static TIM_HandleTypeDef htim_hb;
//Periodo del LED en ms: lo cambia el comando blink y lo lee el comando info
static volatile uint32_t hb_period_ms;

static uint32_t hb_TimerClockHz(void);

//Devuelve la frecuencia del reloj del TIM2
static uint32_t hb_TimerClockHz(void)
{
	//HAL_RCC_GetPCLK1Freq da la frecuencia del bus APB1
	uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

	/* RCC es un puntero a los registros del reloj, con -> se llega al
	 * registro CFGR */
	if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1)
	{
		return pclk1;
	}
	return 2U * pclk1;
}

void heartbeat_Init(uint32_t toggle_ms)
{
	GPIO_InitTypeDef gpio = {0};

	//Habilitando el reloj de GPIOA (LED) y de TIM2
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_TIM2_CLK_ENABLE();

	//PA5 como salida push-pull
	gpio.Pin   = HB_LED_PIN;
	gpio.Mode  = GPIO_MODE_OUTPUT_PP;
	gpio.Pull  = GPIO_NOPULL;
	gpio.Speed = GPIO_SPEED_FREQ_LOW;
	/* HB_LED_PORT es GPIOA, un puntero a los registros del puerto, y &gpio
	 * la direccion de la configuracion del pin */
	HAL_GPIO_Init(HB_LED_PORT, &gpio);

	//Validando el periodo: si esta fuera del rango (50 ms - 5000 ms) usa 250 ms
	if ((toggle_ms < HEARTBEAT_MIN_MS) || (toggle_ms > HEARTBEAT_MAX_MS))
	{
		toggle_ms = 250U;
	}
	hb_period_ms = toggle_ms;

	/* Contador a 10 kHz (prescaler); el periodo (ARR) cuenta toggle_ms x 10
	 * ticks */
	htim_hb.Instance               = HB_TIM;
	htim_hb.Init.Prescaler         = (hb_TimerClockHz() / HB_TICK_HZ) - 1U;
	htim_hb.Init.CounterMode       = TIM_COUNTERMODE_UP;
	htim_hb.Init.Period            = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U;
	htim_hb.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
	htim_hb.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	//HAL_TIM_Base_Init escribe el prescaler y el periodo en el timer
	if (HAL_TIM_Base_Init(&htim_hb) != HAL_OK)
	{
		Error_Handler();
	}

	//NVIC: TIM2 con prioridad 3 y arrancando el timer con interrupcion
	HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0);
	HAL_NVIC_EnableIRQ(TIM2_IRQn);

	//HAL_TIM_Base_Start_IT arranca el contador con su interrupcion
	if (HAL_TIM_Base_Start_IT(&htim_hb) != HAL_OK)
	{
		Error_Handler();
	}
}

/* Cambia el periodo del LED mientras corre; devuelve false si esta fuera de
 * rango (50 a 5000 ms) */
bool heartbeat_SetPeriod(uint32_t toggle_ms)
{
	uint32_t arr;

	if ((toggle_ms < HEARTBEAT_MIN_MS) || (toggle_ms > HEARTBEAT_MAX_MS))
	{
		return false;
	}

	arr = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U;
	hb_period_ms = toggle_ms;
	//escribe el nuevo periodo (ARR) del timer
	__HAL_TIM_SET_AUTORELOAD(&htim_hb, arr);

	//Si el contador ya paso el nuevo ARR, lo reinicia
	if (__HAL_TIM_GET_COUNTER(&htim_hb) > arr)
	{
		__HAL_TIM_SET_COUNTER(&htim_hb, 0U);
	}
	return true;
}

//Devuelve el periodo actual del LED en ms
uint32_t heartbeat_GetPeriod(void)
{
	return hb_period_ms;
}

//Interrupcion del TIM2, le pasa el evento a la HAL
void TIM2_IRQHandler(void)
{
	HAL_TIM_IRQHandler(&htim_hb);
}

//La HAL la llama al terminar el periodo de un timer: si es TIM2, cambia el LED
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	/* htim es un puntero al handle del timer que disparo el callback, con ->
	 * se mira cual timer es */
	if (htim->Instance == HB_TIM)
	{
		//HAL_GPIO_TogglePin invierte el estado del LED
		HAL_GPIO_TogglePin(HB_LED_PORT, HB_LED_PIN);
	}
}
