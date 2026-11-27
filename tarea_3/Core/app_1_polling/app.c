/*
 * app.c  (Etapa 1 - UART por polling)
 * USART2 con llamadas bloqueantes: HAL_UART_Transmit y HAL_UART_Receive.
 * Imprime un banner, una linea "tick" cada segundo y describe cada tecla
 * recibida.
 * Autor: Valentina Lopera Urrego
 */

#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"

#define TX_TIMEOUT_MS  100U  //tiempo maximo que se espera por una transmision
#define RX_TIMEOUT_MS  10U   //cuanto espera app_Loop() por un byte
#define TICK_PERIOD_MS 1000U //una linea "tick" por segundo

static UART_HandleTypeDef huart2; //static: solo este archivo lo usa

static void uart2_Init(void);
static void uart2_SendText(const char *text);

//Configura la UART y manda el banner
void app_Init(void)
{
	uart2_Init();
	uart2_SendText("\r\nStage 1: polling. Type something.\r\n");
}

/* Cada segundo imprime un tick; el resto del tiempo espera un byte y lo
 * describe. Mientras espera dentro de HAL_UART_Receive() no corre nada mas. */
void app_Loop(void)
{
	static uint32_t last_tick_ms = 0U;
	static uint32_t tick_count = 0U;
	uint8_t byte_aux;
	char shown;
	char msg[40];

	/* Una vez por segundo imprime el tiempo: si el lazo se bloquea, el
	 * siguiente tick muestra un salto grande */
	if ((HAL_GetTick() - last_tick_ms) >= TICK_PERIOD_MS)
	{
		last_tick_ms = HAL_GetTick();
		tick_count++;
		(void)snprintf(msg, sizeof msg, "tick %lu at %lu ms\r\n",
		               (unsigned long)tick_count, (unsigned long)last_tick_ms);
		uart2_SendText(msg);
	}

	/* Espera hasta 10 ms por un byte; si llega, lo describe. HAL_UART_Receive
	 * devuelve HAL_OK si llego el byte y HAL_TIMEOUT si no */
	if (HAL_UART_Receive(&huart2, &byte_aux, 1U, RX_TIMEOUT_MS) == HAL_OK)
	{
		/* Si el byte es imprimible lo muestra; si no (como el Enter) muestra
		 * un punto */
		if ((byte_aux >= 0x20U) && (byte_aux < 0x7FU))
		{
			shown = (char)byte_aux;
		}
		else
		{
			shown = '.';
		}
		(void)snprintf(msg, sizeof msg, "rx: '%c' 0x%02X\r\n", shown, byte_aux);
		uart2_SendText(msg);
	}
}

/* USART2 a 115200 8N1 en PA2/PA3, en el mismo orden que heartbeat_Init():
 * relojes, pines, periferico. Sin interrupciones en esta etapa. */
static void uart2_Init(void)
{
	GPIO_InitTypeDef gpio = {0};

	//Habilitando el reloj de USART2 y de GPIOA (sus pines)
	__HAL_RCC_USART2_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();

	//Pines de la UART: PA2 (TX) y PA3 (RX) con AF7
	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
	gpio.Mode      = GPIO_MODE_AF_PP;
	//pull-up porque una linea UART en reposo esta en alto
	gpio.Pull      = GPIO_PULLUP;
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF7_USART2;
	HAL_GPIO_Init(GPIOA, &gpio);

	//Configurando USART2: 115200 baudios, 8N1, transmision y recepcion
	huart2.Instance          = USART2;
	huart2.Init.BaudRate     = 115200U;
	huart2.Init.WordLength   = UART_WORDLENGTH_8B;
	huart2.Init.StopBits     = UART_STOPBITS_1;
	huart2.Init.Parity       = UART_PARITY_NONE;
	huart2.Init.Mode         = UART_MODE_TX_RX;
	huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
	huart2.Init.OverSampling = UART_OVERSAMPLING_16;
	//HAL_UART_Init: escribe los registros de la USART con lo del handle
	if (HAL_UART_Init(&huart2) != HAL_OK)
	{
		Error_Handler();
	}

	//NVIC: nada que hacer, el polling no usa interrupciones
}

//Envia un string y espera a que salga completo (bloqueante)
static void uart2_SendText(const char *text)
{
	/* HAL_UART_Transmit: manda los bytes y espera hasta TX_TIMEOUT_MS; el
	 * (void) ignora el estado a proposito */
	(void)HAL_UART_Transmit(&huart2, (const uint8_t *)text,
	                        (uint16_t)strlen(text), TX_TIMEOUT_MS);
}
