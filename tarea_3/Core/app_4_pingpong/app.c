/*
 ******************************************************************************
 * ETAPAS 4 Y 5 - ping-pong, TX por DMA, comandos y pwm.
 * Valentina Lopera Urrego (Taller V, 2026-S2)
 *
 * DESCRIPCIÓN DEL SISTEMA
 * Diseño final (etapa 4). La recepción usa dos bloques (A y B) que se turnan,
 * y la transmisión también va por DMA, así que responder ya no detiene el
 * programa. Encima están el armado de líneas, el parser y los comandos.
 * La etapa 5 no es una aplicación aparte: agrega a esta misma el comando pwm
 * y el módulo pwm.c, y app_Init() llama a pwm_Init().
 *
 * HARDWARE UTILIZADO
 * - Tarjeta Nucleo STM32F411RE, reloj interno HSI de 16 MHz.
 * - LED LD2 en PA5 (heartbeat, TIM2, 250 ms).
 * - USART2 en PA2 (TX) y PA3 (RX), AF7, 115200 baudios 8N1, por el ST-LINK.
 * - DMA1 stream 5 canal 4 (RX) y stream 6 canal 4 (TX).
 * - Etapa 5: LED externo en PA6 (TIM3_CH1) con resistencia de 330 Ω a 1 kΩ
 *   a GND, PWM de 1 kHz controlado por el comando pwm.
 *
 * FUNCIONAMIENTO
 * Cada bloque de recepción tiene un indicador ready que dice de quién es: si
 * es false lo llena el DMA y si es true lo lee app_Loop(). Si los dos están
 * ocupados, la recepción se pausa y avisa que se perdieron datos, pero nunca
 * se corrompen. Cada byte de cada bloque pasa por line_AddByte(), así un
 * comando partido entre dos bloques se vuelve a armar. Para transmitir,
 * uart2_SendText() solo copia a tx_fill y uart2_Flush(), al final de
 * app_Loop(), lo pasa a tx_dma_buf y arranca el DMA; tx_busy se libera en
 * HAL_UART_TxCpltCallback. Hay tres vectores: USART2, DMA1 stream 5 y DMA1
 * stream 6.
 *
 * Comandos (se escriben en la terminal y terminan con Enter):
 *
 *   Comando        Respuesta
 *   help           lista los comandos
 *   info           uptime en ms y periodo del LED
 *   blink <ms>     cambia el periodo del LED (50 a 5000 ms)
 *   echo <texto>   devuelve el texto
 *   pwm <0..100>   ciclo de trabajo del LED de PA6 (etapa 5)
 ******************************************************************************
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

//pequeno a proposito, las rafagas largas igual se parten en dos
#define RX_BLOCK_SIZE 32U
#define TX_BUF_SIZE   256U //tamano de los buffers de transmision
#define LINE_MAX_LEN  63U  //la linea de comando mas larga, sin el '\0'

//Un bloque de recepcion, tiene los bytes, cuantos llegaron y de quien es
typedef struct
{
	uint8_t data[RX_BLOCK_SIZE];  //el DMA escribe aqui los bytes recibidos
	volatile uint16_t size;       //bytes recibidos, vale cuando ready es true
	//true, el bloque es de app_Loop(). false, es del DMA
	volatile bool ready;
} rx_block_t;

static rx_block_t rx_block[2];                //los dos bloques, A (0) y B (1)
//el bloque que el DMA esta llenando ahora
static volatile uint8_t rx_dma_index = 0U;
//true cuando los dos bloques estan ocupados, no hay recepcion
static volatile bool rx_paused = false;
static volatile uint32_t rx_pause_count = 0U; //cuantas pausas ha habido

static UART_HandleTypeDef huart2;             //handle de USART2
//handle del DMA de recepcion, static porque la HAL guarda un puntero a el
static DMA_HandleTypeDef hdma_usart2_rx;
static DMA_HandleTypeDef hdma_usart2_tx;      //handle del DMA de transmision
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

//aqui se va agregando el texto por enviar
static uint8_t tx_fill[TX_BUF_SIZE];
//cuanto texto hay esperando en tx_fill
static uint16_t tx_fill_len = 0U;
/* el DMA lee de aqui mientras envia, static porque el DMA lo sigue usando
 * despues de volver */
static uint8_t tx_dma_buf[TX_BUF_SIZE];
//true mientras el DMA esta enviando
static volatile bool tx_busy = false;

//la linea que se esta escribiendo, +1 para el '\0'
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

/* Configura la UART y el PWM, deja el banner listo para enviar y arranca la
 * recepcion */
void app_Init(void)
{
	uart2_Init();
	pwm_Init(); //la salida PWM, en 0 %
	uart2_SendText("\r\nStage 4: ping-pong reception.\r\n> ");
	uart2_StartRx();
}

/* Usa el siguiente bloque cuando el DMA ya lo termino, lo devuelve y
 * reinicia la recepcion si estaba en pausa */
void app_Loop(void)
{
	static uint8_t read_index = 0U; //bloque que le toca leer a app_Loop()
	static uint32_t reported_errors = 0U;
	static uint32_t reported_pauses = 0U;
	char msg[64];
	bool restart_aux;
	uint16_t i;

	//Usando el siguiente bloque, si el DMA ya lo termino
	if (rx_block[read_index].ready)
	{
		/* Cada byte del bloque pasa por el mismo armador de lineas, asi un
		 * comando partido entre dos bloques se vuelve a armar */
		for (i = 0U; i < rx_block[read_index].size; i++)
		{
			line_AddByte(rx_block[read_index].data[i]);
		}

		/* Devolviendo el bloque, con las interrupciones apagadas para que el
		 * callback no se meta en el medio */
		__disable_irq();
		rx_block[read_index].ready = false;
		restart_aux = rx_paused;
		rx_paused = false;
		__enable_irq();

		if (restart_aux)
		{
			//la recepcion estaba esperando este bloque
			rx_dma_index = read_index;
			uart2_StartRx();
		}
		//los bloques se usan por turnos, A, B, A...
		read_index = (uint8_t)(1U - read_index);
	}

	//Avisando lo que vieron las interrupciones
	if (rx_error_count != reported_errors)
	{
		reported_errors = rx_error_count;
		(void)snprintf(msg, sizeof msg,
		               "\r\n[uart error 0x%02lX, reception restarted]\r\n",
		               (unsigned long)rx_last_error);
		uart2_SendText(msg);
	}
	if (rx_pause_count != reported_pauses)
	{
		reported_pauses = rx_pause_count;
		uart2_SendText(
			"\r\n[reception paused: both blocks busy, data lost]\r\n");
	}

	//Empezando a enviar el texto que esta esperando
	uart2_Flush();
}

//Interrupcion de USART2, IDLE, errores y fin de una transmision
void USART2_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart2);
}

/* Interrupcion del DMA1 stream 5, bloque lleno (TC) y errores del DMA de
 * recepcion */
void DMA1_Stream5_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

//Interrupcion del DMA1 stream 6, aqui avisa su avance el stream de transmision
void DMA1_Stream6_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

/* La HAL la llama justo antes de escribir los registros de la USART, dentro
 * de HAL_UART_Init. Junta todo el hardware de USART2, relojes, pines, los
 * dos DMA y el NVIC. huart es un puntero al handle de la UART que disparo el
 * callback */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
	GPIO_InitTypeDef gpio = {0};

	if (huart->Instance != USART2)
	{
		return;
	}

	//Habilitando el reloj de USART2, GPIOA (sus pines) y el controlador DMA1
	__HAL_RCC_USART2_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_DMA1_CLK_ENABLE();

	//Pines de la UART: PA2 (TX) y PA3 (RX) con AF7
	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
	gpio.Mode      = GPIO_MODE_AF_PP;
	gpio.Pull      = GPIO_PULLUP;
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF7_USART2;
	/* GPIOA es un puntero a los registros del puerto y &gpio la direccion de
	 * la estructura con la configuracion del pin */
	HAL_GPIO_Init(GPIOA, &gpio);

	//DMA de recepcion, el stream 5 canal 4 es la linea de peticion de USART2_RX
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
	hdma_usart2_rx.Init.Mode                = DMA_NORMAL;
	hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;
	hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
	//&hdma_usart2_rx es la direccion del handle del DMA
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
	{
		Error_Handler();
	}
	/* el handle de la UART conoce su DMA de recepcion. la HAL guarda en el
	 * handle de la UART la direccion de hdma_usart2_rx, por eso es static */
	__HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);

	/* DMA de transmision, el stream 6 canal 4 es la linea de peticion de
	 * USART2_TX */
	hdma_usart2_tx.Instance                 = DMA1_Stream6;
	hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;
	//de memoria al registro de datos de la UART
	hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
	hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
	hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;
	hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
	hdma_usart2_tx.Init.Mode                = DMA_NORMAL;
	hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;
	hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)
	{
		Error_Handler();
	}
	//el handle de la UART conoce su DMA de transmision
	__HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx);

	//NVIC, los dos DMA y USART2, todos con prioridad 2
	HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
	HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* La HAL la llama dentro de la interrupcion cuando llega un bloque (IDLE o
 * TC). Le entrega el bloque lleno a app_Loop() y recibe en el otro si esta
 * libre */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	uint8_t filled_index;
	uint8_t other_index;

	//HT (medio buffer) no termina la recepcion, por eso se ignora
	if ((huart->Instance == USART2) &&
	    (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT))
	{
		filled_index = rx_dma_index;
		other_index = (uint8_t)(1U - filled_index);

		rx_block[filled_index].size = Size;
		//desde ahora app_Loop() es el dueno
		rx_block[filled_index].ready = true;
		if (!rx_block[other_index].ready)
		{
			rx_dma_index = other_index; //el otro bloque esta libre, se usa
			uart2_StartRx();
		}
		else
		{
			//los dos estan ocupados, app_Loop() reinicia despues
			rx_paused = true;
			rx_pause_count++;
		}
	}
}

/* La HAL la llama dentro de la interrupcion cuando el ultimo byte salio de
 * USART2. Libera la transmision para que uart2_Flush() mande el siguiente
 * texto */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	/* la flecha -> llega a un campo de lo que apunta el puntero, aqui
	 * Instance dice cual USART disparo el callback */
	if (huart->Instance == USART2)
	{
		tx_busy = false;
	}
}

/* La HAL la llama dentro de la interrupcion cuando USART2 reporta un error.
 * Anota el error y, si la recepcion no esta en pausa, la reinicia */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2)
	{
		rx_last_error = HAL_UART_GetError(huart);
		rx_error_count++;
		if (huart->gState == HAL_UART_STATE_READY)
		{
			tx_busy = false; //un error de transmision tambien termina aqui
		}
		if (!rx_paused)
		{
			uart2_StartRx(); //todo error detiene la recepcion
		}
	}
}

/* Llena el handle de USART2 y llama a HAL_UART_Init(), que llama a
 * HAL_UART_MspInit() */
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
	/* &huart2 es la direccion del handle (un puntero), asi la HAL puede leer
	 * y escribir su configuracion */
	if (HAL_UART_Init(&huart2) != HAL_OK)
	{
		Error_Handler();
	}
}

/* Arranca la recepcion por DMA en el bloque rx_dma_index, hasta la linea
 * IDLE o hasta que el bloque se llene. La HAL prende sola la interrupcion de
 * medio buffer (HT), aqui se apaga */
static void uart2_StartRx(void)
{
	/* rx_block[...].data es un arreglo, ya es un puntero a su primer byte,
	 * ahi escribe el DMA */
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data,
	                                 RX_BLOCK_SIZE) == HAL_OK)
	{
		__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
	}
}

/* Agrega bytes al texto que espera para enviarse y vuelve de una. Si no
 * caben, se descarta todo el pedazo, nada espera y nada se corta. data es un
 * puntero al primer byte que se quiere enviar */
static void uart2_SendBytes(const uint8_t *data, uint16_t length)
{
	if (length > (TX_BUF_SIZE - tx_fill_len))
	{
		return;
	}
	/* memcpy copia bytes y no se detiene en el '\0'. &tx_fill[tx_fill_len]
	 * es la direccion del primer sitio libre de tx_fill, memcpy copia desde
	 * data hasta ahi */
	memcpy(&tx_fill[tx_fill_len], data, length);
	tx_fill_len = (uint16_t)(tx_fill_len + length);
}

//Agrega un string al texto que espera para enviarse (mira uart2_SendBytes())
static void uart2_SendText(const char *text)
{
	//(const uint8_t *)text es un cast, el mismo puntero visto como bytes
	uart2_SendBytes((const uint8_t *)text, (uint16_t)strlen(text));
}

/* Se llama al final de cada app_Loop(). Si el DMA esta libre y hay texto
 * esperando, lo copia a tx_dma_buf y arranca el DMA, asi app_Loop() puede
 * seguir agregando texto */
static void uart2_Flush(void)
{
	if ((!tx_busy) && (tx_fill_len > 0U))
	{
		memcpy(tx_dma_buf, tx_fill, tx_fill_len);
		tx_busy = true; //primero esto, el callback puede ser muy rapido
		/* arranca el DMA y vuelve de una. tx_dma_buf es un arreglo, ya es un
		 * puntero a su primer byte, de ahi lee el DMA mientras envia */
		if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK)
		{
			tx_fill_len = 0U;
		}
		else
		{
			tx_busy = false; //no arranco, se intenta de nuevo la proxima vez
		}
	}
}

/* Agrega un byte a la linea y le hace eco. Enter (\r, \n o \r\n) termina la
 * linea y llama a line_Execute() */
static void line_AddByte(uint8_t new_byte)
{
	//el byte anterior, sirve para detectar el \r\n
	static uint8_t previous_byte = 0U;

	if ((new_byte == '\n') && (previous_byte == '\r'))
	{
		previous_byte = new_byte;
		return; //segunda parte del \r\n, ya se atendio
	}
	previous_byte = new_byte;

	if ((new_byte == '\r') || (new_byte == '\n')) //fin de linea
	{
		uart2_SendText("\r\n");
		line_Execute();
		uart2_SendText("> ");
	}
	else if (line_len < LINE_MAX_LEN)
	{
		line[line_len] = (char)new_byte;
		line_len++;
		//&new_byte es la direccion del byte, asi se copia a tx_fill
		uart2_SendBytes(&new_byte, 1U); //eco, se agrega al texto por enviar
	}
	else
	{
		line_too_long = true; //sigue leyendo pero rechaza la linea
	}
}

/* Convierte la linea en string C, la analiza, ejecuta el comando y la vacia
 * para la siguiente. Si la linea esta vacia no hace nada */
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
		/* line es un arreglo, al pasarlo a una funcion se manda como puntero
		 * a su primer caracter */
		line[line_len] = '\0'; //ahora si es un string C
		//&cmd es la direccion de la estructura que la funcion va a llenar
		if (cmdParser_Parse(line, &cmd)) //false para una linea vacia
		{
			/* reply es un arreglo y se pasa como puntero a su primer
			 * caracter, ahi se escribe la respuesta */
			commands_Execute(&cmd, reply, sizeof reply);
			uart2_SendText(reply);
			uart2_SendText("\r\n");
		}
	}
	line_len = 0U;
	line_too_long = false;
}
