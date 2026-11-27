/*
 * app.c  (Etapa 3 - recepcion por DMA terminada por la linea IDLE)
 * El DMA1 copia cada byte de USART2 a un buffer sin ayuda de la CPU y la linea
 * IDLE avisa cuando termino una rafaga. Esta etapa solo imprime cada bloque;
 * los comandos vuelven en la etapa 4.
 * Autor: Valentina Lopera Urrego
 */

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"

#define TX_TIMEOUT_MS 100U //tiempo maximo que se espera por una transmision
//pequeno a proposito: facil de llenar en los experimentos
#define RX_DMA_SIZE   32U

static UART_HandleTypeDef huart2;        //handle de USART2
//handle del DMA de recepcion; static porque la HAL guarda un puntero a el
static DMA_HandleTypeDef hdma_usart2_rx;
//el DMA escribe aqui los bytes recibidos
static uint8_t rx_dma_buf[RX_DMA_SIZE];
//la deja el callback y la baja app_Loop()
static volatile bool rx_event_ready = false;
static volatile uint16_t rx_event_size = 0U; //cuantos bytes tiene el bloque
//por que termino el bloque (IDLE, TC o HT)
static volatile uint32_t rx_event_type = 0U;
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

static void uart2_Init(void);
static void uart2_StartRx(void);
static void uart2_SendText(const char *text);
static void print_Block(uint32_t event_type, uint16_t size);
static void event_Name(uint32_t event_type, char *name, size_t name_size);

//Configura la UART, manda el banner y arranca la primera recepcion
void app_Init(void)
{
	uart2_Init();
	uart2_SendText("\r\nStage 3: DMA reception, ended by IDLE.\r\n");
	uart2_StartRx();
}

/* Si el callback dejo un bloque, lo reclama y lo imprime; tambien reporta
 * los errores de recepcion */
void app_Loop(void)
{
	static uint32_t reported_errors = 0U;
	uint16_t size_aux;
	uint32_t type_aux;
	char msg[64];

	if (rx_event_ready)
	{
		//reclamando el evento: ningun callback puede cambiarlo en medio
		__disable_irq();
		size_aux = rx_event_size;
		type_aux = rx_event_type;
		rx_event_ready = false;
		__enable_irq();

		print_Block(type_aux, size_aux);
	}

	if (rx_error_count != reported_errors)
	{
		reported_errors = rx_error_count;
		(void)snprintf(msg, sizeof msg,
		               "\r\n[uart error 0x%02lX, reception restarted]\r\n",
		               (unsigned long)rx_last_error);
		uart2_SendText(msg);
	}
}

//---- Lado de la interrupcion ----

//Interrupcion de USART2: aqui llegan la linea IDLE y los errores de recepcion
void USART2_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart2);
}

/* Interrupcion del DMA1 stream 5: aqui llegan "buffer lleno" (TC) y los
 * errores del DMA. Sin este vector la HAL no se entera de que el DMA
 * termino. */
void DMA1_Stream5_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* La HAL la llama justo antes de escribir los registros de la USART (dentro
 * de HAL_UART_Init). Es __weak en la HAL: definimos la nuestra. Reune todo
 * el hardware de USART2: relojes, pines, DMA y NVIC. */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
	GPIO_InitTypeDef gpio = {0};

	if (huart->Instance != USART2)
	{
		return;
	}

	/* Habilitando el reloj de USART2, de GPIOA (sus pines) y del controlador
	 * DMA1 */
	__HAL_RCC_USART2_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	//debe ir antes de HAL_DMA_Init o el DMA ignora lo que se le escriba
	__HAL_RCC_DMA1_CLK_ENABLE();

	//Pines de la UART: PA2 (TX) y PA3 (RX) con AF7
	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
	gpio.Mode      = GPIO_MODE_AF_PP;
	gpio.Pull      = GPIO_PULLUP;
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF7_USART2;
	HAL_GPIO_Init(GPIOA, &gpio);

	//DMA de recepcion: stream 5, canal 4 es el de USART2_RX
	hdma_usart2_rx.Instance                 = DMA1_Stream5;
	hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;
	//del registro de datos de la UART a memoria
	hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
	//siempre el mismo registro de datos
	hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
	//una posicion mas del buffer en cada byte
	hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;
	hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
	//se detiene al llenar el buffer
	hdma_usart2_rx.Init.Mode                = DMA_NORMAL;
	hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;
	hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
	{
		Error_Handler();
	}
	//el handle de la UART conoce su DMA (y al reves)
	__HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);

	//NVIC: interrupcion del DMA (TC y errores) y de USART2 (IDLE y errores)
	HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* La HAL la llama, dentro de la interrupcion, cuando llego un bloque (IDLE o
 * TC). Size es la cantidad de bytes que hay ahora en rx_dma_buf. Anuncia el
 * bloque y reinicia la recepcion. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart->Instance == USART2)
	{
		rx_event_size = Size;
		//por que termino: IDLE, TC o HT
		rx_event_type = HAL_UARTEx_GetRxEventType(huart);
		rx_event_ready = true;
		//el DMA llena el mismo buffer otra vez, desde el inicio
		uart2_StartRx();
	}
}

/* La HAL la llama, dentro de la interrupcion, cuando USART2 reporta un
 * error. En modo DMA todo error detiene la recepcion: se anota y se
 * reinicia. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2)
	{
		rx_last_error = HAL_UART_GetError(huart);
		rx_error_count++;
		uart2_StartRx();
	}
}

//---- Funciones privadas ----

/* Llena el handle de USART2 y llama a HAL_UART_Init(), que llama a
 * HAL_UART_MspInit(); aqui solo quedan los ajustes de la UART */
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

/* Arranca una recepcion por DMA en rx_dma_buf, hasta la linea IDLE o hasta
 * que el buffer se llene. La HAL enciende sola la interrupcion de medio
 * buffer (HT); aqui se apaga. */
static void uart2_StartRx(void)
{
	//arranca el DMA y la interrupcion IDLE
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma_buf,
	                                 RX_DMA_SIZE) == HAL_OK)
	{
		__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
	}
}

//Envia un string y espera a que salga completo (bloqueante)
static void uart2_SendText(const char *text)
{
	(void)HAL_UART_Transmit(&huart2, (const uint8_t *)text,
	                        (uint16_t)strlen(text), TX_TIMEOUT_MS);
}

/* Imprime un bloque como [TIPO nn bytes] 'texto'; los bytes que no se pueden
 * ver (como \r) salen como '.' */
static void print_Block(uint32_t event_type, uint16_t size)
{
	char name[5];                    //sitio para "IDLE" + '\0'
	char text[RX_DMA_SIZE + 1U];
	char msg[RX_DMA_SIZE + 32U];
	uint16_t i;

	if (size > RX_DMA_SIZE)
	{
		size = RX_DMA_SIZE; //nunca leer mas alla del buffer
	}
	for (i = 0U; i < size; i++)
	{
		if ((rx_dma_buf[i] >= 0x20U) && (rx_dma_buf[i] < 0x7FU))
		{
			text[i] = (char)rx_dma_buf[i];
		}
		else
		{
			text[i] = '.';
		}
	}
	text[size] = '\0';

	event_Name(event_type, name, sizeof name);
	(void)snprintf(msg, sizeof msg, "[%s %2u bytes] '%s'\r\n",
	               name, (unsigned int)size, text);
	uart2_SendText(msg);
}

/* Escribe el nombre del evento en name[]; el arreglo es de quien llama, asi
 * que sigue existiendo al volver */
static void event_Name(uint32_t event_type, char *name, size_t name_size)
{
	switch (event_type)
	{
	case HAL_UART_RXEVENT_IDLE:
		(void)snprintf(name, name_size, "IDLE");
		break;
	case HAL_UART_RXEVENT_TC:
		(void)snprintf(name, name_size, "TC");
		break;
	case HAL_UART_RXEVENT_HT:
		(void)snprintf(name, name_size, "HT");
		break;
	default:
		(void)snprintf(name, name_size, "?");
		break;
	}
}
