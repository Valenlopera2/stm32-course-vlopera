/*
 * app.c  (Etapa 4 - recepcion ping-pong, transmision por DMA y comandos)
 * Diseno final. La recepcion usa dos bloques (A y B) que se turnan, asi el DMA
 * nunca escribe en el bloque que app_Loop() esta leyendo. La transmision tambien
 * va por DMA, de modo que enviar una respuesta ya no detiene el programa.
 * Encima vuelven el ensamblador de lineas, el parser y los comandos de la etapa 2.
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
#include "pwm.h"

#define RX_BLOCK_SIZE 32U  /* pequeno a proposito: las rafagas largas igual se parten en dos */
#define TX_BUF_SIZE   256U
#define LINE_MAX_LEN  63U  /* la linea de comando mas larga, sin el '\0' */

/* Un bloque de recepcion: los bytes, cuantos llegaron y de quien es */
typedef struct
{
	uint8_t data[RX_BLOCK_SIZE];  /* el DMA escribe aqui los bytes recibidos */
	volatile uint16_t size;       /* bytes recibidos; valido cuando ready es true */
	volatile bool ready;          /* true: el bloque pertenece a app_Loop() */
} rx_block_t;

static rx_block_t rx_block[2];                /* los dos bloques: A (0) y B (1) */
static volatile uint8_t rx_dma_index = 0U;    /* el bloque que el DMA esta llenando ahora */
static volatile bool rx_paused = false;       /* los dos bloques ocupados: sin recepcion */
static volatile uint32_t rx_pause_count = 0U;

static UART_HandleTypeDef huart2;
static DMA_HandleTypeDef hdma_usart2_rx;      /* static: la HAL guarda un puntero a el */
static DMA_HandleTypeDef hdma_usart2_tx;
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

static uint8_t tx_fill[TX_BUF_SIZE];          /* app_Loop() agrega el texto aqui */
static uint16_t tx_fill_len = 0U;
static uint8_t tx_dma_buf[TX_BUF_SIZE];       /* el DMA lee de aqui mientras envia */
static volatile bool tx_busy = false;         /* true mientras el DMA esta enviando */

static char line[LINE_MAX_LEN + 1U];
static uint16_t line_len = 0U;
static bool line_too_long = false;

static void uart2_Init(void);
static void uart2_StartRx(void);
static void uart2_SendText(const char *text);
static void uart2_SendBytes(const uint8_t *data, uint16_t length);
static void uart2_Flush(void);
static void line_AddByte(uint8_t new_byte);
static void line_Execute(void);

/* Corre una vez, despues del reloj y el heartbeat.
 * Configura USART2, deja el banner en espera de envio y arranca la recepcion. */
void app_Init(void)
{
	uart2_Init();
	pwm_Init(); /* la salida PWM, en 0 % */
	uart2_SendText("\r\nStage 4: ping-pong reception.\r\n> ");
	uart2_StartRx();
}

/* Corre para siempre desde main(). Usa el siguiente bloque cuando el DMA ya lo
 * termino, lo devuelve y reinicia la recepcion si estaba en pausa. */
void app_Loop(void)
{
	static uint8_t read_index = 0U;
	static uint32_t reported_errors = 0U;
	static uint32_t reported_pauses = 0U;
	char msg[64];
	bool restart_aux;
	uint16_t i;

	/* 1. Usando el siguiente bloque, si el DMA ya lo termino */
	if (rx_block[read_index].ready)
	{
		/* Pasando cada byte del bloque por el mismo ensamblador de lineas: un comando
		 * partido entre dos bloques se vuelve a armar byte a byte */
		for (i = 0U; i < rx_block[read_index].size; i++)
		{
			line_AddByte(rx_block[read_index].data[i]);
		}

		__disable_irq(); /* devolviendo el bloque */
		rx_block[read_index].ready = false;
		restart_aux = rx_paused;
		rx_paused = false;
		__enable_irq();

		if (restart_aux)
		{
			rx_dma_index = read_index; /* la recepcion esperaba este bloque */
			uart2_StartRx();
		}
		read_index = (uint8_t)(1U - read_index); /* los bloques se usan por turnos: A, B, A... */
	}

	/* 2. Reportando lo que vieron las interrupciones */
	if (rx_error_count != reported_errors)
	{
		reported_errors = rx_error_count;
		(void)snprintf(msg, sizeof msg, "\r\n[uart error 0x%02lX, reception restarted]\r\n",
		               (unsigned long)rx_last_error);
		uart2_SendText(msg);
	}
	if (rx_pause_count != reported_pauses)
	{
		reported_pauses = rx_pause_count;
		uart2_SendText("\r\n[reception paused: both blocks busy, data lost]\r\n");
	}

	/* 3. Empezando a enviar el texto que esta esperando */
	uart2_Flush();
}

/* ---- Lado de la interrupcion ---------------------------------------------- */

/* Vector de USART2: IDLE, errores y el fin de una transmision */
void USART2_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart2);
}

/* Vector del DMA1 stream 5: "bloque lleno" (TC) y errores del DMA de recepcion */
void DMA1_Stream5_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* Vector del DMA1 stream 6: el stream de transmision informa su avance aqui */
void DMA1_Stream6_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

/* La HAL la llama justo antes de escribir los registros de la USART.
 * Reune todo el hardware alrededor de USART2: relojes, pines, dos DMA y NVIC. */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
	GPIO_InitTypeDef gpio = {0};

	if (huart->Instance != USART2)
	{
		return;
	}

	/* 1. Relojes: USART2 (en APB1), GPIOA (sus pines) y el controlador DMA1 */
	__HAL_RCC_USART2_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_DMA1_CLK_ENABLE();

	/* 2. Pines: PA2 = TX, PA3 = RX, ambos entregados a USART2 con AF7 */
	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
	gpio.Mode      = GPIO_MODE_AF_PP;
	gpio.Pull      = GPIO_PULLUP;
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF7_USART2;
	HAL_GPIO_Init(GPIOA, &gpio);

	/* 3. DMA de recepcion: stream 5, canal 4 es la linea de peticion de USART2_RX */
	hdma_usart2_rx.Instance                 = DMA1_Stream5;
	hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;
	hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
	hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE; /* mismo registro de datos */
	hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;  /* siguiente posicion del buffer */
	hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
	hdma_usart2_rx.Init.Mode                = DMA_NORMAL;
	hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;
	hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
	{
		Error_Handler();
	}
	__HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);

	/* 3b. DMA de transmision: stream 6, canal 4 es la linea de peticion de USART2_TX */
	hdma_usart2_tx.Instance                 = DMA1_Stream6;
	hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;
	hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
	hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE; /* mismo registro de datos */
	hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;  /* siguiente posicion del buffer */
	hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
	hdma_usart2_tx.Init.Mode                = DMA_NORMAL;
	hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;
	hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)
	{
		Error_Handler();
	}
	__HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx);

	/* 4. NVIC: los dos DMA y USART2, todos con prioridad 2 */
	HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
	HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* La HAL la llama, dentro de una interrupcion, cuando llego un bloque (IDLE o TC).
 * Entrega el bloque lleno a app_Loop() y recibe en el otro, si esta libre. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	uint8_t filled_index;
	uint8_t other_index;

	if ((huart->Instance == USART2) &&
	    (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT))
	{
		filled_index = rx_dma_index;
		other_index = (uint8_t)(1U - filled_index);

		rx_block[filled_index].size = Size;
		rx_block[filled_index].ready = true; /* desde ahora app_Loop() es su dueno */
		if (!rx_block[other_index].ready)
		{
			rx_dma_index = other_index; /* el otro bloque esta libre: usarlo */
			uart2_StartRx();
		}
		else
		{
			rx_paused = true; /* los dos ocupados: app_Loop() reinicia mas tarde */
			rx_pause_count++;
		}
	}
}

/* La HAL la llama, dentro de una interrupcion, cuando el ultimo byte salio de USART2.
 * Libera la transmision para que uart2_Flush() pueda enviar el siguiente texto. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2)
	{
		tx_busy = false;
	}
}

/* La HAL la llama, dentro de una interrupcion, cuando USART2 reporta un error.
 * Anota el error y, si la recepcion no esta en pausa, la reinicia. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2)
	{
		rx_last_error = HAL_UART_GetError(huart);
		rx_error_count++;
		if (huart->gState == HAL_UART_STATE_READY)
		{
			tx_busy = false; /* un error de transmision tambien termina aqui */
		}
		if (!rx_paused)
		{
			uart2_StartRx(); /* todo error detiene la recepcion */
		}
	}
}

/* ---- Funciones privadas --------------------------------------------------- */

/* Llena el handle de USART2 y llama a HAL_UART_Init(), que llama a HAL_UART_MspInit() */
static void uart2_Init(void)
{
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
}

/* Arranca una recepcion por DMA en el bloque rx_dma_index, hasta una linea IDLE o
 * hasta que el bloque se llene. La HAL tambien enciende HT; aqui se apaga. */
static void uart2_StartRx(void)
{
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data,
	                                 RX_BLOCK_SIZE) == HAL_OK)
	{
		__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
	}
}

/* Agrega bytes al texto que espera para enviarse y vuelve de inmediato.
 * Si no caben, se descarta la pieza completa: nada espera, nada se corta. */
static void uart2_SendBytes(const uint8_t *data, uint16_t length)
{
	if (length > (TX_BUF_SIZE - tx_fill_len))
	{
		return;
	}
	memcpy(&tx_fill[tx_fill_len], data, length);
	tx_fill_len = (uint16_t)(tx_fill_len + length);
}

/* Agrega un string C al texto que espera para enviarse (ver uart2_SendBytes()) */
static void uart2_SendText(const char *text)
{
	uart2_SendBytes((const uint8_t *)text, (uint16_t)strlen(text));
}

/* Se llama al final de cada app_Loop(). Si el DMA esta libre y hay texto esperando,
 * lo copia a tx_dma_buf y arranca el DMA, para que app_Loop() siga agregando texto. */
static void uart2_Flush(void)
{
	if ((!tx_busy) && (tx_fill_len > 0U))
	{
		memcpy(tx_dma_buf, tx_fill, tx_fill_len);
		tx_busy = true; /* primero esto: el callback puede ser muy rapido */
		if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK)
		{
			tx_fill_len = 0U;
		}
		else
		{
			tx_busy = false; /* no arranco: se intenta de nuevo la proxima vez */
		}
	}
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
		uart2_SendBytes(&new_byte, 1U); /* eco: se agrega al texto por enviar */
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
		if (cmdParser_Parse(line, &cmd)) /* false para una linea vacia */
		{
			commands_Execute(&cmd, reply, sizeof reply);
			uart2_SendText(reply);
			uart2_SendText("\r\n");
		}
	}
	line_len = 0U;
	line_too_long = false;
}
