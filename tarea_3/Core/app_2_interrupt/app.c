/*
 * app.c  (Etapa 2 - recepcion por interrupcion)
 * USART2 recibe un byte por interrupcion y lo guarda en un ring buffer;
 * app_Loop() arma lineas y ejecuta comandos: help, info, blink <ms>, echo <texto>.
 * Autor: Valentina Lopera Urrego
 */

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"
#include "cmd_parser.h"
#include "commands.h"

#define TX_TIMEOUT_MS 100U
#define RX_RING_SIZE  64U /* debe ser potencia de dos */
#define LINE_MAX_LEN  63U /* la linea mas larga, sin el '\0' */

static UART_HandleTypeDef huart2;
static uint8_t rx_byte;                   /* aqui la HAL deja cada byte recibido */
static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head = 0U;    /* lo escribe solo la interrupcion */
static volatile uint16_t rx_tail = 0U;    /* lo escribe solo app_Loop() */
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

static char line[LINE_MAX_LEN + 1U];
static uint16_t line_len = 0U;
static bool line_too_long = false;

static void uart2_Init(void);
static void uart2_StartRx(void);
static void uart2_SendText(const char *text);
static void rx_ring_Put(uint8_t byte_to_put);
static bool rx_ring_Get(uint8_t *byte_to_get);
static void line_AddByte(uint8_t new_byte);
static void line_Execute(void);

/* Corre una vez, despues del reloj y el heartbeat.
 * Configura USART2, imprime el banner y arranca la primera recepcion. */
void app_Init(void)
{
	uart2_Init();
	uart2_SendText("\r\nStage 2: interrupt reception.\r\n> ");
	uart2_StartRx();
}

/* Corre para siempre desde main(). Saca cada byte que la interrupcion guardo
 * en el ring, lo pasa a la linea y reporta cualquier error de recepcion. */
void app_Loop(void)
{
	static uint32_t reported_errors = 0U;
	uint8_t byte_aux;
	char msg[64];

	/* 1. Vaciando el ring: cada byte pasa a la linea en vez de imprimirse */
	while (rx_ring_Get(&byte_aux))
	{
		line_AddByte(byte_aux);
	}

	/* 2. Reportando los errores de recepcion que vio la interrupcion */
	if (rx_error_count != reported_errors)
	{
		reported_errors = rx_error_count;
		(void)snprintf(msg, sizeof msg, "\r\n[uart error 0x%02lX, reception restarted]\r\n",
		               (unsigned long)rx_last_error);
		uart2_SendText(msg);
	}
}

/* ---- Lado de la interrupcion ---------------------------------------------- */

/* Vector de USART2: el nombre debe coincidir con la tabla del startup.
 * Solo pasa el evento a la HAL, que averigua que paso. */
void USART2_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart2);
}

/* La HAL la llama, dentro de la interrupcion, cuando llego el byte pedido.
 * Definimos nuestra version porque la de la HAL es __weak (un hueco vacio).
 * Guarda el byte en el ring y pide el siguiente. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2)
	{
		rx_ring_Put(rx_byte);
		uart2_StartRx(); /* pidiendo a la HAL el siguiente byte */
	}
}

/* La HAL la llama, dentro de la interrupcion, cuando USART2 reporta un error.
 * Anota el error y reinicia la recepcion. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2)
	{
		rx_last_error = HAL_UART_GetError(huart);
		rx_error_count++;
		uart2_StartRx(); /* un overrun detiene la recepcion: arrancarla otra vez */
	}
}

/* ---- Funciones privadas --------------------------------------------------- */

/* USART2 a 115200 8N1 en PA2/PA3 y con permiso para interrumpir a la CPU.
 * Los pasos 1 a 3 son los de la etapa 1; el paso 4 es nuevo. */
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

	/* 4. NVIC: aceptando USART2, con prioridad 2 (mas urgente que el heartbeat) */
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* Pide a la HAL recibir un byte por interrupcion en rx_byte.
 * Vuelve de inmediato; el byte llega despues por HAL_UART_RxCpltCallback(). */
static void uart2_StartRx(void)
{
	/* HAL_BUSY es normal tras un error de trama o ruido: la recepcion sigue activa */
	(void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1U);
}

/* Envia un string C y espera a que salga completo (bloqueante, como en la etapa 1) */
static void uart2_SendText(const char *text)
{
	(void)HAL_UART_Transmit(&huart2, (const uint8_t *)text,
	                        (uint16_t)strlen(text), TX_TIMEOUT_MS);
}

/* Ring buffer, lado productor: se llama solo desde la interrupcion.
 * Guarda el byte en rx_head. Si el ring esta lleno, el byte se descarta. */
static void rx_ring_Put(uint8_t byte_to_put)
{
	uint16_t next = (uint16_t)((rx_head + 1U) & (RX_RING_SIZE - 1U));

	if (next != rx_tail)
	{
		rx_ring[rx_head] = byte_to_put;
		rx_head = next;
	}
}

/* Ring buffer, lado consumidor: se llama solo desde app_Loop().
 * Copia el byte mas viejo en *byte_to_get. Devuelve false si el ring esta vacio. */
static bool rx_ring_Get(uint8_t *byte_to_get)
{
	if (rx_tail == rx_head)
	{
		return false;
	}
	*byte_to_get = rx_ring[rx_tail];
	rx_tail = (uint16_t)((rx_tail + 1U) & (RX_RING_SIZE - 1U));
	return true;
}

/* Agrega un byte recibido a la linea que se esta escribiendo y le hace eco.
 * Enter (\r, \n o \r\n) termina la linea y ejecuta line_Execute(). */
static void line_AddByte(uint8_t new_byte)
{
	static uint8_t previous_byte = 0U;

	if ((new_byte == '\n') && (previous_byte == '\r'))
	{
		previous_byte = new_byte;
		return; /* segunda mitad de "\r\n": ya se atendio */
	}
	previous_byte = new_byte;

	if ((new_byte == '\r') || (new_byte == '\n')) /* fin de linea */
	{
		uart2_SendText("\r\n");
		line_Execute();
		uart2_SendText("> ");
	}
	else if (line_len < LINE_MAX_LEN)
	{
		line[line_len] = (char)new_byte;
		line_len++;
		(void)HAL_UART_Transmit(&huart2, &new_byte, 1U, TX_TIMEOUT_MS); /* eco */
	}
	else
	{
		line_too_long = true; /* sigue leyendo, pero rechaza la linea */
	}
}

/* Convierte la linea terminada en string C, la analiza y ejecuta el comando;
 * luego la vacia para la siguiente. Las lineas vacias se ignoran. */
static void line_Execute(void)
{
	cmd_t cmd;
	char reply[96];

	if (line_too_long)
	{
		uart2_SendText("error: line too long\r\n");
	}
	else
	{
		line[line_len] = '\0'; /* el contrato del string C */
		if (cmdParser_Parse(line, &cmd)) /* false si la linea esta vacia */
		{
			commands_Execute(&cmd, reply, sizeof reply);
			uart2_SendText(reply);
			uart2_SendText("\r\n");
		}
	}
	line_len = 0U;
	line_too_long = false;
}
