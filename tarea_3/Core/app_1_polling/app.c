/*
 ******************************************************************************
 * ETAPA 1 - UART por polling. Valentina Lopera Urrego (Taller V, 2026-S2)
 *
 * DESCRIPCIÓN DEL SISTEMA
 * La tarjeta habla por el puerto serie con llamadas bloqueantes. Imprime un
 * banner al arrancar, una línea "tick" cada segundo y describe cada tecla que
 * se escribe en la terminal.
 *
 * HARDWARE UTILIZADO
 * - Tarjeta Nucleo STM32F411RE, reloj interno HSI de 16 MHz.
 * - LED LD2 en PA5 (heartbeat, TIM2, 250 ms).
 * - USART2 en PA2 (TX) y PA3 (RX), AF7, 115200 baudios 8N1. Va al ST-LINK y
 *   aparece en el PC como /dev/ttyACM0, solo se necesita el cable USB.
 *
 * FUNCIONAMIENTO
 * uart2_Init() sigue el mismo orden de siempre: relojes, pines y periférico.
 * app_Loop() cada segundo manda un tick con HAL_UART_Transmit y el resto del
 * tiempo espera hasta 10 ms un byte con HAL_UART_Receive. Las dos llamadas
 * bloquean a la CPU mientras esperan, y si llegan bytes mientras se está
 * imprimiendo, el receptor se desborda (overrun) y los pierde. Eso lo arregla
 * la etapa 2.
 ******************************************************************************
 */

#include <stdio.h>         //para armar textos, snprintf escribe un texto dentro de una variable
#include <string.h>        //para medir un texto con strlen (cuantos caracteres tiene)
#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, timers, interrupciones)
#include "app.h"           //las funciones app_Init() y app_Loop() que llama el main
#include "system.h"        //Error_Handler(), por si algo falla

#define TX_TIMEOUT_MS  100U  //tiempo maximo que espera al transmitir
#define RX_TIMEOUT_MS  10U   //cuanto espera por un byte en la recepcion
#define TICK_PERIOD_MS 1000U //imprime un tick cada segundo

static UART_HandleTypeDef huart2; //static, solo este archivo lo usa

static void uart2_Init(void);                 //Prototipo: configura la UART
static void uart2_SendText(const char *text); //Prototipo: envia o agrega un string

//Configura la UART y manda el banner
void app_Init(void)
{
	uart2_Init();                                                //Configura la UART
	uart2_SendText("\r\nStage 1: polling. Type something.\r\n"); //Banner de la etapa 1
}

/* Cada segundo imprime un tick, el resto del tiempo espera un byte y lo
 * describe. Mientras espera en HAL_UART_Receive() no pasa nada mas */
void app_Loop(void)
{
	static uint32_t last_tick_ms = 0U; //Momento del ultimo tick
	static uint32_t tick_count = 0U;   //Cuenta los ticks
	uint8_t byte_aux;                  //Byte recibido
	char shown;                        //Caracter que se muestra
	char msg[40];                      //Texto armado, 40 caracteres alcanzan

	/* Una vez por segundo imprime el tiempo: si el lazo se bloquea, el
	 * siguiente tick muestra un salto grande */
	if ((HAL_GetTick() - last_tick_ms) >= TICK_PERIOD_MS) //Paso 1 s desde el ultimo tick?
	{
		last_tick_ms = HAL_GetTick();                             //Guarda el momento de este tick
		tick_count++;                                             //Un tick mas
		(void)snprintf(msg, sizeof msg, "tick %lu at %lu ms\r\n", //Arma el texto del tick con el contador y el tiempo
		               (unsigned long)tick_count, (unsigned long)last_tick_ms);
		uart2_SendText(msg); //Envia el texto armado
	}

	/* Espera hasta 10 ms por un byte, si llega lo describe. HAL_UART_Receive
	 * da HAL_OK si llego el byte y HAL_TIMEOUT si no. &byte_aux es la
	 * direccion de la variable, ahi deja la HAL el byte que llega */
	if (HAL_UART_Receive(&huart2, &byte_aux, 1U, RX_TIMEOUT_MS) == HAL_OK) //Espera 1 byte, llego?
	{
		/* Si el byte es imprimible lo muestra; si no (como el Enter) muestra
		 * un punto */
		if ((byte_aux >= 0x20U) && (byte_aux < 0x7FU)) //Es un caracter imprimible?
		{
			shown = (char)byte_aux; //Imprimible: lo muestra tal cual
		}
		else //Si no
		{
			shown = '.'; //No imprimible: muestra un punto
		}
		(void)snprintf(msg, sizeof msg, "rx: '%c' 0x%02X\r\n", shown, byte_aux); //Arma el texto: caracter y hex
		uart2_SendText(msg);                                            //Envia el texto armado
	}
}

/* Configura USART2 a 115200 8N1 en PA2 y PA3, en el mismo orden del
 * heartbeat, relojes, pines y periferico. Aqui no se usan interrupciones */
static void uart2_Init(void)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura

	__HAL_RCC_USART2_CLK_ENABLE(); //Habilitando el reloj de USART2 y de GPIOA (sus pines)
	__HAL_RCC_GPIOA_CLK_ENABLE();  //Reloj de GPIOA

	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3; //Pines de la UART: PA2 (TX) y PA3 (RX) con AF7
	gpio.Mode      = GPIO_MODE_AF_PP;         //Funcion alterna, push-pull
	gpio.Pull      = GPIO_PULLUP;             //pull-up porque la linea de la UART en reposo esta en alto
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;    //Velocidad alta, para 115200
	gpio.Alternate = GPIO_AF7_USART2;         //Funcion alterna 7: USART2
	/* GPIOA es un puntero a los registros del puerto y &gpio la direccion de
	 * la estructura con la configuracion del pin */
	HAL_GPIO_Init(GPIOA, &gpio); //Aplica la configuracion al puerto GPIOA

	huart2.Instance          = USART2;               //Configurando USART2: 115200 baudios, 8N1, transmision y recepcion
	huart2.Init.BaudRate     = 115200U;              //115200 baudios
	huart2.Init.WordLength   = UART_WORDLENGTH_8B;   //8 bits de datos
	huart2.Init.StopBits     = UART_STOPBITS_1;      //1 bit de parada
	huart2.Init.Parity       = UART_PARITY_NONE;     //Sin paridad
	huart2.Init.Mode         = UART_MODE_TX_RX;      //Transmite y recibe
	huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;  //Sin control de flujo
	huart2.Init.OverSampling = UART_OVERSAMPLING_16; //Sobremuestreo x16
	/* HAL_UART_Init escribe los registros de la USART con lo que dejamos en
	 * el handle. &huart2 es la direccion del handle (un puntero), asi la HAL
	 * puede leer y escribir su configuracion */
	if (HAL_UART_Init(&huart2) != HAL_OK) //Aplica la config de la UART
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}

	//NVIC: nada que hacer, el polling no usa interrupciones
}

/* Envia un string y espera a que salga completo (bloqueante). text es un
 * puntero (*) al primer caracter del string, no se copia el string, solo se
 * pasa donde empieza */
static void uart2_SendText(const char *text)
{
	/* HAL_UART_Transmit manda los bytes y espera hasta TX_TIMEOUT_MS, el
	 * (void) es para ignorar el resultado a proposito. (const uint8_t *)text
	 * es un cast, el puntero es el mismo pero visto como bytes, que es lo
	 * que pide la HAL */
	(void)HAL_UART_Transmit(&huart2, (const uint8_t *)text, //Manda el string y espera a que salga (bloqueante)
	                        (uint16_t)strlen(text), TX_TIMEOUT_MS);
}
