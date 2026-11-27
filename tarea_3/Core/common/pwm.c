/*
 * pwm.c  (Etapa 5)
 * TIM3 canal 1 en PA6, 1 kHz, ciclo de trabajo de 0 a 100 %.
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, timers, interrupciones)
#include "pwm.h"           //para arrancar el PWM y cambiar el ciclo de trabajo
#include "system.h"        //Error_Handler(), por si algo falla

#define PWM_TICK_HZ      1000000U //el contador corre a 1 MHz: 1 tick = 1 us
#define PWM_PERIOD_TICKS 1000U    //1000 ticks = 1 ms = 1 kHz

static TIM_HandleTypeDef htim_pwm; //handle del TIM3, guarda su configuracion y su estado
static bool pwm_started = false;   //true cuando pwm_Init() ya corrio
static uint32_t pwm_duty = 0U;     //ultimo ciclo de trabajo, en %

static uint32_t pwm_TimerClockHz(void); //Prototipo: frecuencia del reloj del TIM3

/* Configura TIM3 canal 1 como salida PWM de 1 kHz en PA6 y la arranca en 0
 * %. Sigue el mismo orden de siempre, relojes, pin, timer, canal y arranque */
void pwm_Init(void)
{
	GPIO_InitTypeDef gpio = {0};      //Configuracion del pin, en 0 para no dejar basura
	TIM_OC_InitTypeDef channel = {0}; //configuracion del canal de salida (output compare)

	__HAL_RCC_GPIOA_CLK_ENABLE(); //Habilitando el reloj de GPIOA (el pin) y de TIM3 (el timer)
	__HAL_RCC_TIM3_CLK_ENABLE();  //Reloj de TIM3

	gpio.Pin       = GPIO_PIN_6;          //PA6 con la funcion alterna AF2, el pin lo maneja el canal 1 del TIM3
	gpio.Mode      = GPIO_MODE_AF_PP;     //Funcion alterna, push-pull
	gpio.Pull      = GPIO_NOPULL;         //Sin resistencia interna
	gpio.Speed     = GPIO_SPEED_FREQ_LOW; //Velocidad baja
	gpio.Alternate = GPIO_AF2_TIM3;       //Funcion alterna 2: TIM3
	/* GPIOA es un puntero a los registros del puerto y &gpio la direccion de
	 * la configuracion del pin */
	HAL_GPIO_Init(GPIOA, &gpio); //Aplica la configuracion al puerto GPIOA

	/* Base de tiempo, cuenta a 1 MHz hasta 999 y asi un periodo dura 1 ms (1
	 * kHz) */
	htim_pwm.Instance               = TIM3;                             //El timer es TIM3
	htim_pwm.Init.Prescaler         = (pwm_TimerClockHz() / PWM_TICK_HZ) - 1U; //Contador a 1 MHz, menos 1
	htim_pwm.Init.CounterMode       = TIM_COUNTERMODE_UP;               //El contador sube
	htim_pwm.Init.Period            = PWM_PERIOD_TICKS - 1U;            //Periodo: 1000 ticks, menos 1 (1 ms)
	htim_pwm.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;           //Sin division extra del reloj
	htim_pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;    //un valor nuevo se aplica al final del periodo
	if (HAL_TIM_PWM_Init(&htim_pwm) != HAL_OK)                //HAL_TIM_PWM_Init deja el timer listo para generar PWM
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}

	/* Canal 1, la salida esta en alto mientras el contador este por debajo
	 * del valor de comparacion */
	channel.OCMode     = TIM_OCMODE_PWM1;     //Modo PWM1: alto mientras el contador < compare
	channel.Pulse      = 0U;                  //arrancando en 0 %
	channel.OCPolarity = TIM_OCPOLARITY_HIGH; //Salida activa en alto
	channel.OCFastMode = TIM_OCFAST_DISABLE;  //Sin modo rapido
	/* &htim_pwm y &channel son direcciones, la HAL lee la configuracion del
	 * canal desde ahi */
	if (HAL_TIM_PWM_ConfigChannel(&htim_pwm, &channel, TIM_CHANNEL_1) != HAL_OK) //Configura el canal 1
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}

	/* Arrancando la salida, no hace falta interrupcion porque el timer
	 * maneja el pin solo */
	if (HAL_TIM_PWM_Start(&htim_pwm, TIM_CHANNEL_1) != HAL_OK) //Arranca la salida PWM
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	pwm_started = true; //Ya quedo arrancado
}

/* Cambia el ciclo de trabajo, devuelve false si esta fuera de rango o si
 * pwm_Init() no se llamo */
bool pwm_SetDuty(uint32_t percent)
{
	if ((!pwm_started) || (percent > 100U)) //No arrancado o fuera de rango?
	{
		return false; //Devuelve false
	}
	pwm_duty = percent;                             //Guarda el ciclo de trabajo
	__HAL_TIM_SET_COMPARE(&htim_pwm, TIM_CHANNEL_1, //El valor de comparacion es el porcentaje x 10 (1000 ticks = 100 %)
	                      percent * (PWM_PERIOD_TICKS / 100U));
	return true; //Devuelve true
}

//Devuelve el ultimo ciclo de trabajo programado, en %
uint32_t pwm_GetDuty(void)
{
	return pwm_duty; //El ultimo ciclo de trabajo
}

/* Devuelve la frecuencia del reloj del TIM3, que esta en APB1 (PCLK1, o el
 * doble si el divisor no es 1) */
static uint32_t pwm_TimerClockHz(void)
{
	uint32_t pclk1 = HAL_RCC_GetPCLK1Freq(); //HAL_RCC_GetPCLK1Freq da la frecuencia del bus APB1

	/* RCC es un puntero a los registros del reloj, con -> se llega al
	 * registro CFGR */
	if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) //El divisor de APB1 es 1?
	{
		return pclk1; //Misma frecuencia del bus
	}
	return 2U * pclk1; //El hardware duplica la frecuencia
}
