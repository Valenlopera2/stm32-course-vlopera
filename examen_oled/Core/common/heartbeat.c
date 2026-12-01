/*
 * heartbeat.c
 * El LED LD2 (PA5) cambia de estado en cada interrupcion del TIM2.
 * Si LD2 deja de parpadear, la CPU esta atascada.
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, timers, interrupciones)
#include "heartbeat.h"     //para cambiar y leer el periodo del LED (blink e info)
#include "system.h"        //Error_Handler(), por si algo falla

#define HB_TIM      TIM2       //timer del latido, se decide TIM2 (32 bits, en APB1)
#define HB_TICK_HZ  10000U     //El contador corre a 10 kHz: 1 tick = 0,1 ms
#define HB_LED_PORT GPIOA      //puerto del LED
#define HB_LED_PIN  GPIO_PIN_5 //LD2, el LED verde de la placa (PA5)

static TIM_HandleTypeDef htim_hb;      //Handle del TIM2: guarda su configuracion y su estado
static volatile uint32_t hb_period_ms; //Periodo del LED en ms: lo cambia el comando blink y lo lee el comando info

static uint32_t hb_TimerClockHz(void); //Prototipo, para poder usarla antes de definirla

//Devuelve la frecuencia del reloj del TIM2
static uint32_t hb_TimerClockHz(void)
{
	uint32_t pclk1 = HAL_RCC_GetPCLK1Freq(); //HAL_RCC_GetPCLK1Freq da la frecuencia del bus APB1

	/* RCC es un puntero a los registros del reloj, con -> se llega al registro CFGR */
	if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) //Se decide si el divisor de APB1 es 1
	{
		return pclk1; //Divisor 1: el timer recibe la misma frecuencia del bus
	}
	return 2U * pclk1; //Divisor distinto de 1: el hardware duplica la frecuencia de los timers
}

//Configura el TIM2 y el LED, y arranca el latido con el periodo pedido
void heartbeat_Init(uint32_t toggle_ms)
{
	GPIO_InitTypeDef gpio = {0}; //Estructura con la configuracion del pin, en 0 para no dejar basura

	__HAL_RCC_GPIOA_CLK_ENABLE(); //Habilitando el reloj de GPIOA (LED) y de TIM2
	__HAL_RCC_TIM2_CLK_ENABLE();

	gpio.Pin   = HB_LED_PIN;          //PA5 como salida push-pull: el pin maneja el LED directamente
	gpio.Mode  = GPIO_MODE_OUTPUT_PP; //Salida push-pull: empuja a 1 y a 0 con el mismo pin
	gpio.Pull  = GPIO_NOPULL;         //Sin resistencia interna, el LED ya tiene la suya
	gpio.Speed = GPIO_SPEED_FREQ_LOW; //Velocidad baja, alcanza para un LED y hace menos ruido
	/* HB_LED_PORT es GPIOA, un puntero a los registros del puerto */
	HAL_GPIO_Init(HB_LED_PORT, &gpio); //&gpio es la direccion de la configuracion del pin

	if ((toggle_ms < HEARTBEAT_MIN_MS) || (toggle_ms > HEARTBEAT_MAX_MS)) //Fuera de 50 a 5000 ms? usa 250 ms
	{
		toggle_ms = 250U; //Valor por defecto cuando piden uno que no sirve
	}
	hb_period_ms = toggle_ms; //Guarda el periodo que quedo, para que blink e info lo puedan ver

	htim_hb.Instance               = HB_TIM; //Que timer es: el TIM2
	/* Se resta 1 porque el hardware cuenta desde 0 */
	htim_hb.Init.Prescaler         = (hb_TimerClockHz() / HB_TICK_HZ) - 1U; //Contador a 10 kHz (16 MHz / 1600), menos 1
	htim_hb.Init.CounterMode       = TIM_COUNTERMODE_UP;                //El contador sube de 0 hasta el periodo
	/* El periodo (ARR) cuenta toggle_ms x 10 ticks, menos 1 porque cuenta desde 0. Con 250 ms da 2499 */
	htim_hb.Init.Period            = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U; //ARR: ms x 10 ticks, menos 1
	htim_hb.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;            //Sin division extra del reloj del timer
	htim_hb.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;    //Sin buffer en el ARR, el cambio se aplica ya
	if (HAL_TIM_Base_Init(&htim_hb) != HAL_OK)                          //Escribe prescaler y periodo en el timer
	{
		Error_Handler(); //Si no se pudo configurar el timer, no se sigue
	}

	HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0); //NVIC: TIM2 con prioridad 3 (la menos urgente) y arrancando el timer
	HAL_NVIC_EnableIRQ(TIM2_IRQn);         //Habilita la interrupcion del TIM2 en el NVIC (la segunda llave)

	if (HAL_TIM_Base_Start_IT(&htim_hb) != HAL_OK) //HAL_TIM_Base_Start_IT arranca el contador con su interrupcion
	{
		Error_Handler(); //Si no arranco, no se sigue
	}
}

/* Cambia el periodo del LED mientras corre; devuelve false si esta fuera de
 * rango (50 a 5000 ms) */
bool heartbeat_SetPeriod(uint32_t toggle_ms)
{
	uint32_t arr; //Nuevo valor del ARR del timer

	if ((toggle_ms < HEARTBEAT_MIN_MS) || (toggle_ms > HEARTBEAT_MAX_MS)) //Periodo valido: 50 a 5000 ms
	{
		return false; //No sirve: no se cambia nada y se avisa con false
	}

	arr = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U; //Pasa de ms a ticks (x 10) y resta 1, igual que en heartbeat_Init()
	hb_period_ms = toggle_ms;                      //Guarda el periodo nuevo para que info lo pueda leer
	__HAL_TIM_SET_AUTORELOAD(&htim_hb, arr);       //escribe el nuevo periodo (ARR) del timer

	/* Si ya paso, tardaria muchisimo en volver a dar la vuelta (TIM2 es de 32 bits) */
	if (__HAL_TIM_GET_COUNTER(&htim_hb) > arr) //Se decide si el contador ya paso el nuevo ARR
	{
		__HAL_TIM_SET_COUNTER(&htim_hb, 0U); //Reinicia el contador para que el periodo nuevo se note de una vez
	}
	return true; //Todo bien
}

//Devuelve el periodo actual del LED en ms
uint32_t heartbeat_GetPeriod(void)
{
	return hb_period_ms; //El ultimo periodo que se guardo
}

//Interrupcion del TIM2, le pasa el evento a la HAL
void TIM2_IRQHandler(void)
{
	HAL_TIM_IRQHandler(&htim_hb); //La HAL revisa que paso y llama al callback que toque
}

//La HAL la llama al terminar el periodo de un timer: si es TIM2, cambia el LED
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	/* htim es un puntero al handle del timer que disparo el callback, con -> se mira cual timer es. La HAL
	 * la llama para cualquier timer */
	if (htim->Instance == HB_TIM) //Se decide si es el nuestro (htim es un puntero)
	{
		HAL_GPIO_TogglePin(HB_LED_PORT, HB_LED_PIN); //HAL_GPIO_TogglePin invierte el estado del LED
	}
}
