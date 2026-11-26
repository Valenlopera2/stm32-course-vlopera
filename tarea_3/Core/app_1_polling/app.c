/*
 * app.c  (Etapa 1 - UART por polling)
 * USART2 con llamadas bloqueantes: HAL_UART_Transmit y HAL_UART_Receive.
 * Imprime un banner, una linea "tick" cada segundo y describe cada tecla recibida.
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

/* Corre una vez, despues del reloj y el heartbeat: configura USART2 y manda el banner */
void app_Init(void)
{
	uart2_Init();
	uart2_SendText("\r\nStage 1: polling. Type something.\r\n");
}

/* Corre para siempre desde main(). Cada segundo imprime un tick; el resto del tiempo
 * espera hasta RX_TIMEOUT_MS por un byte y lo describe. Mientras espera dentro de
 * HAL_UART_Receive() no corre nada mas. */
void app_Loop(void)
{
	static uint32_t last_tick_ms = 0U;
	static uint32_t tick_count = 0U;
	uint8_t byte_aux;
	char shown;
	char msg[40];

	/* 1. Una vez por segundo: muestra que el lazo esta vivo, y cuando */
	if ((HAL_GetTick() - last_tick_ms) >= TICK_PERIOD_MS)
	{
		last_tick_ms = HAL_GetTick();
		tick_count++;
		(void)snprintf(msg, sizeof msg, "tick %lu at %lu ms\r\n",
		               (unsigned long)tick_count, (unsigned long)last_tick_ms);
		uart2_SendText(msg);
	}

	/* 2. Esperando hasta RX_TIMEOUT_MS por un byte y luego describiendolo */
	if (HAL_UART_Receive(&huart2, &byte_aux, 1U, RX_TIMEOUT_MS) == HAL_OK)
	{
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

	/* 1. Relojes: USART2 (en APB1) y GPIOA (sus pines) */
	__HAL_RCC_USART2_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();

	/* 2. Pines: PA2 = TX, PA3 = RX, ambos entregados a USART2 con AF7 */
	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
	gpio.Mode      = GPIO_MODE_AF_PP;
	gpio.Pull      = GPIO_PULLUP; /* una linea UART en reposo esta en alto */
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF7_USART2;
	HAL_GPIO_Init(GPIOA, &gpio);

	/* 3. Periferico: 115200 baudios, 8N1, TX y RX, sin control de flujo */
	huart2.Instance          = USART2;
	huart2.Init.BaudRate     = 115200U;
	huart2.Init.WordLength   = UART_WORDLENGTH_8B;
	huart2.Init.StopBits     = UART_STOPBITS_1;
	huart2.Init.Parity       = UART_PARITY_NONE;
	huart2.Init.Mode         = UART_MODE_TX_RX;
	huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
	huart2.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart2) != HAL_OK)
	{
		Error_Handler();
	}

	/* 4. NVIC: nada que hacer, el polling no usa interrupciones */
}

/* Envia un string C y espera a que salga completo (bloqueante).
 * Perder un mensaje de texto no es grave aqui, por eso se ignora el estado. */
static void uart2_SendText(const char *text)
{
	(void)HAL_UART_Transmit(&huart2, (const uint8_t *)text,
	                        (uint16_t)strlen(text), TX_TIMEOUT_MS);
}
