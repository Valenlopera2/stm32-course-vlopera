/*
 * pwm.c
 * TIM3 canal 1 en PA6 (Arduino D12), 1 kHz, ciclo de trabajo de 0 a 100 %.
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h"
#include "pwm.h"
#include "system.h"

#define PWM_TICK_HZ      1000000U //el contador corre a 1 MHz: 1 tick = 1 us
#define PWM_PERIOD_TICKS 1000U    //1000 ticks = 1 ms = 1 kHz

//handle del TIM3, guarda su configuracion y su estado
static TIM_HandleTypeDef htim_pwm;
static bool pwm_started = false;   //true cuando pwm_Init() ya corrio
static uint32_t pwm_duty = 0U;     //ultimo ciclo de trabajo, en %

static uint32_t pwm_TimerClockHz(void);

/* Configura TIM3 canal 1 como salida PWM de 1 kHz en PA6 y la arranca en 0
 * %. Sigue el mismo orden de siempre, relojes, pin, timer, canal y arranque */
void pwm_Init(void)
{
	GPIO_InitTypeDef gpio = {0};
	//configuracion del canal de salida (output compare)
	TIM_OC_InitTypeDef channel = {0};

	//Habilitando el reloj de GPIOA (el pin) y de TIM3 (el timer)
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_TIM3_CLK_ENABLE();

	//PA6 con la funcion alterna AF2, el pin lo maneja el canal 1 del TIM3
	gpio.Pin       = GPIO_PIN_6;
	gpio.Mode      = GPIO_MODE_AF_PP;
	gpio.Pull      = GPIO_NOPULL;
	gpio.Speed     = GPIO_SPEED_FREQ_LOW;
	gpio.Alternate = GPIO_AF2_TIM3;
	/* GPIOA es un puntero a los registros del puerto y &gpio la direccion de
	 * la configuracion del pin */
	HAL_GPIO_Init(GPIOA, &gpio);

	/* Base de tiempo, cuenta a 1 MHz hasta 999 y asi un periodo dura 1 ms (1
	 * kHz) */
	htim_pwm.Instance               = TIM3;
	htim_pwm.Init.Prescaler         = (pwm_TimerClockHz() / PWM_TICK_HZ) - 1U;
	htim_pwm.Init.CounterMode       = TIM_COUNTERMODE_UP;
	htim_pwm.Init.Period            = PWM_PERIOD_TICKS - 1U;
	htim_pwm.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
	//un valor nuevo se aplica al final del periodo
	htim_pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	//HAL_TIM_PWM_Init deja el timer listo para generar PWM
	if (HAL_TIM_PWM_Init(&htim_pwm) != HAL_OK)
	{
		Error_Handler();
	}

	/* Canal 1, la salida esta en alto mientras el contador este por debajo
	 * del valor de comparacion */
	channel.OCMode     = TIM_OCMODE_PWM1;
	channel.Pulse      = 0U; //arrancando en 0 %
	channel.OCPolarity = TIM_OCPOLARITY_HIGH;
	channel.OCFastMode = TIM_OCFAST_DISABLE;
	/* &htim_pwm y &channel son direcciones, la HAL lee la configuracion del
	 * canal desde ahi */
	if (HAL_TIM_PWM_ConfigChannel(&htim_pwm, &channel, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}

	/* Arrancando la salida, no hace falta interrupcion porque el timer
	 * maneja el pin solo */
	if (HAL_TIM_PWM_Start(&htim_pwm, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
	pwm_started = true;
}

/* Cambia el ciclo de trabajo, devuelve false si esta fuera de rango o si
 * pwm_Init() no se llamo */
bool pwm_SetDuty(uint32_t percent)
{
	if ((!pwm_started) || (percent > 100U))
	{
		return false;
	}
	pwm_duty = percent;
	//El valor de comparacion es el porcentaje x 10 (1000 ticks = 100 %)
	__HAL_TIM_SET_COMPARE(&htim_pwm, TIM_CHANNEL_1,
	                      percent * (PWM_PERIOD_TICKS / 100U));
	return true;
}

//Devuelve el ultimo ciclo de trabajo programado, en %
uint32_t pwm_GetDuty(void)
{
	return pwm_duty;
}

/* Devuelve la frecuencia del reloj del TIM3, que esta en APB1 (PCLK1, o el
 * doble si el divisor no es 1) */
static uint32_t pwm_TimerClockHz(void)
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
