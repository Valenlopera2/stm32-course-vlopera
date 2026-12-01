/*
 * uart2.c
 * USART2 (PA2 TX, PA3 RX, AF7) a 115200 8N1 por el ST-LINK.
 * Recepcion: dos bloques (A y B) que se turnan, cada uno se llena por DMA
 * hasta la linea IDLE o hasta llenarse. Transmision: el texto se acumula en
 * tx_fill y uart2_Flush() lo pasa a tx_dma_buf y arranca el DMA.
 * Es el mismo diseno de la etapa 4 de la tarea 3, sacado de app.c a un modulo
 * para que la app del examen quede mas corta.
 * DMA1 stream 5 canal 4 (RX) y stream 6 canal 4 (TX).
 * Autor: Valentina Lopera Urrego
 */

#include <stdbool.h>       //para poder usar bool, true y false
#include <stdio.h>         //para armar textos, snprintf escribe un texto dentro de una variable
#include <string.h>        //para medir un texto (strlen) y copiar bytes (memcpy)
#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, interrupciones)
#include "uart2.h"         //las funciones publicas de este modulo
#include "system.h"        //Error_Handler(), por si algo falla

#define TX_BUF_SIZE 512U //tamano de los buffers de transmision, mas grande que en la tarea 3 por el stream de datos

//Un bloque de recepcion, tiene los bytes, cuantos llegaron y de quien es
typedef struct
{
	uint8_t data[UART2_RX_BLOCK_SIZE]; //el DMA escribe aqui los bytes recibidos
	volatile uint16_t size;            //bytes recibidos, vale cuando ready es true
	volatile bool ready;               //true, el bloque es de la app. false, es del DMA
} rx_block_t;

static rx_block_t rx_block[2];                //los dos bloques, A (0) y B (1)
static volatile uint8_t rx_dma_index = 0U;    //el bloque que el DMA esta llenando ahora
static volatile bool rx_paused = false;       //true cuando los dos bloques estan ocupados, no hay recepcion
static volatile uint32_t rx_pause_count = 0U; //cuantas pausas ha habido
static volatile uint32_t rx_error_count = 0U; //cuantos errores de recepcion hubo
static volatile uint32_t rx_last_error = 0U;  //codigo del ultimo error

static UART_HandleTypeDef huart2;        //handle de USART2
static DMA_HandleTypeDef hdma_usart2_rx; //handle del DMA de recepcion, static porque la HAL guarda un puntero a el
static DMA_HandleTypeDef hdma_usart2_tx; //handle del DMA de transmision

static uint8_t tx_fill[TX_BUF_SIZE];    //aqui se va agregando el texto por enviar
static uint16_t tx_fill_len = 0U;       //cuanto texto hay esperando en tx_fill
static uint8_t tx_dma_buf[TX_BUF_SIZE]; //el DMA lee de aqui mientras envia
static volatile bool tx_busy = false;   //true mientras el DMA esta enviando

static void uart2_StartRx(void);  //Prototipo: arranca la recepcion en el bloque rx_dma_index
static void uart2_Report(void);   //Prototipo: avisa los errores y pausas que vieron las interrupciones

/* Llena el handle de USART2 y llama a HAL_UART_Init(), que llama a
 * HAL_UART_MspInit(). Despues arranca la recepcion */
void uart2_Init(void)
{
	huart2.Instance          = USART2;               //La UART es USART2
	huart2.Init.BaudRate     = 115200U;              //115200 baudios
	huart2.Init.WordLength   = UART_WORDLENGTH_8B;   //8 bits de datos
	huart2.Init.StopBits     = UART_STOPBITS_1;      //1 bit de parada
	huart2.Init.Parity       = UART_PARITY_NONE;     //Sin paridad
	huart2.Init.Mode         = UART_MODE_TX_RX;      //Transmite y recibe
	huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;  //Sin control de flujo
	huart2.Init.OverSampling = UART_OVERSAMPLING_16; //Sobremuestreo x16
	if (HAL_UART_Init(&huart2) != HAL_OK)            //Aplica la config de la UART
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	uart2_StartRx(); //Arranca la recepcion en el bloque A
}

/* Si el siguiente bloque ya esta listo, lo copia en dst, lo devuelve al DMA
 * y reinicia la recepcion si estaba en pausa. Devuelve cuantos bytes copio
 * (0 si no habia nada). dst debe tener UART2_RX_BLOCK_SIZE bytes */
uint16_t uart2_Read(uint8_t *dst)
{
	static uint8_t read_index = 0U; //bloque que le toca leer a la app
	uint16_t size = 0U;             //bytes copiados
	bool restart_aux;               //si estaba en pausa y hay que reiniciar la recepcion

	uart2_Report(); //Primero los avisos de errores y pausas

	if (rx_block[read_index].ready) //El DMA ya termino este bloque?
	{
		size = rx_block[read_index].size;                 //Cuantos bytes tiene
		memcpy(dst, rx_block[read_index].data, size);     //Copia los bytes a quien llama

		__disable_irq();                    //Apaga las interrupciones un momento para que el callback no se meta
		rx_block[read_index].ready = false; //El bloque vuelve a ser del DMA
		restart_aux = rx_paused;            //Recuerda si estaba en pausa
		rx_paused = false;                  //Ya no esta en pausa
		__enable_irq();                     //Las vuelve a encender

		if (restart_aux) //Estaba en pausa?
		{
			rx_dma_index = read_index; //la recepcion estaba esperando este bloque
			uart2_StartRx();           //Arranca la recepcion
		}
		read_index = (uint8_t)(1U - read_index); //los bloques se usan por turnos, A, B, A...
	}
	return size; //0 si no habia bloque listo
}

/* Agrega bytes al texto que espera para enviarse y vuelve de una. Si no
 * caben, se descarta todo el pedazo, nada espera y nada se corta */
void uart2_SendBytes(const uint8_t *data, uint16_t len)
{
	if (len > (TX_BUF_SIZE - tx_fill_len)) //No cabe en tx_fill?
	{
		return; //Se descarta el pedazo
	}
	memcpy(&tx_fill[tx_fill_len], data, len);    //Copia los bytes al final de tx_fill
	tx_fill_len = (uint16_t)(tx_fill_len + len); //Ahora hay mas texto en espera
}

//Agrega un string al texto que espera para enviarse
void uart2_SendText(const char *text)
{
	uart2_SendBytes((const uint8_t *)text, (uint16_t)strlen(text)); //Manda el string como bytes
}

//Cuanto espacio libre queda en tx_fill, sirve para no llenar el buffer con el stream
uint16_t uart2_TxFree(void)
{
	return (uint16_t)(TX_BUF_SIZE - tx_fill_len); //Lo que falta para llenarse
}

/* Si el DMA esta libre y hay texto esperando, lo copia a tx_dma_buf y
 * arranca el DMA, asi la app puede seguir agregando texto */
void uart2_Flush(void)
{
	if ((!tx_busy) && (tx_fill_len > 0U)) //DMA libre y hay texto esperando?
	{
		memcpy(tx_dma_buf, tx_fill, tx_fill_len); //Pasa el texto en espera al buffer del DMA
		tx_busy = true;                           //primero esto, el callback puede ser muy rapido
		if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK) //Arranca el envio por DMA
		{
			tx_fill_len = 0U; //Ya no queda texto en espera
		}
		else //Si no
		{
			tx_busy = false; //no arranco, se intenta de nuevo la proxima vez
		}
	}
}

//Arranca la recepcion por DMA en el bloque rx_dma_index, hasta la linea IDLE o hasta llenarse
static void uart2_StartRx(void)
{
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data, //Arranca el DMA con IDLE en el bloque
	                                 UART2_RX_BLOCK_SIZE) == HAL_OK)
	{
		__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT); //Apaga la interrupcion de medio buffer (HT)
	}
}

//Avisa por la terminal los errores y las pausas que anotaron las interrupciones
static void uart2_Report(void)
{
	static uint32_t reported_errors = 0U; //Errores que ya se avisaron
	static uint32_t reported_pauses = 0U; //Pausas que ya se avisaron
	char msg[64];                         //Texto armado para el aviso

	if (rx_error_count != reported_errors) //Hay errores nuevos?
	{
		reported_errors = rx_error_count; //Ya se avisaron estos errores
		(void)snprintf(msg, sizeof msg, "\r\n[uart error 0x%02lX, reception restarted]\r\n",
		               (unsigned long)rx_last_error); //Arma el aviso
		uart2_SendText(msg);                          //Lo envia
	}
	if (rx_pause_count != reported_pauses) //Hay pausas nuevas?
	{
		reported_pauses = rx_pause_count;                                     //Ya se avisaron
		uart2_SendText("\r\n[reception paused: both blocks busy, data lost]\r\n"); //Avisa que se perdieron datos
	}
}

//Interrupcion de USART2, IDLE, errores y fin de una transmision
void USART2_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart2); //La HAL atiende lo que paso en USART2
}

//Interrupcion del DMA1 stream 5 (recepcion)
void DMA1_Stream5_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_rx); //La HAL atiende el DMA de recepcion
}

//Interrupcion del DMA1 stream 6 (transmision)
void DMA1_Stream6_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_tx); //La HAL atiende el DMA de transmision
}

/* La HAL la llama dentro de HAL_UART_Init. Junta todo el hardware de USART2,
 * relojes, pines, los dos DMA y el NVIC */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura

	if (huart->Instance != USART2) //No es USART2? entonces no hace nada
	{
		return; //Sale de la funcion
	}

	__HAL_RCC_USART2_CLK_ENABLE(); //Habilitando el reloj de USART2
	__HAL_RCC_GPIOA_CLK_ENABLE();  //Reloj de GPIOA
	__HAL_RCC_DMA1_CLK_ENABLE();   //Reloj del controlador DMA1

	/* Configurando los pines PA2 (TX) y PA3 (RX) */
	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3; //Pines de la UART
	gpio.Mode      = GPIO_MODE_AF_PP;         //Funcion alterna, push-pull
	gpio.Pull      = GPIO_PULLUP;             //Pull-up: la linea en reposo esta en alto
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;    //Velocidad alta, para 115200
	gpio.Alternate = GPIO_AF7_USART2;         //Funcion alterna 7: USART2
	HAL_GPIO_Init(GPIOA, &gpio);              //Aplica la configuracion al puerto GPIOA

	/* DMA de recepcion: el stream 5 canal 4 es la linea de peticion de USART2_RX */
	hdma_usart2_rx.Instance                 = DMA1_Stream5;         //Stream 5 del DMA1
	hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;        //Canal 4
	hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY; //Del registro de datos de la UART a memoria
	hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;     //Siempre el mismo registro de datos
	hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;      //Una posicion mas del buffer en cada byte
	hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;  //Periferico de a bytes
	hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;  //Memoria de a bytes
	hdma_usart2_rx.Init.Mode                = DMA_NORMAL;           //Normal: se detiene al llenarse
	hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;    //Prioridad alta
	hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE; //Sin FIFO
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)                    //Configura el DMA de RX
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	__HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx); //Une el handle de la UART con el DMA de RX

	/* DMA de transmision: el stream 6 canal 4 es la linea de peticion de USART2_TX */
	hdma_usart2_tx.Instance                 = DMA1_Stream6;         //Stream 6 del DMA1
	hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;        //Canal 4
	hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH; //De memoria al registro de datos de la UART
	hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;     //Siempre el mismo registro de datos
	hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;      //Una posicion mas del buffer en cada byte
	hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;  //Periferico de a bytes
	hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;  //Memoria de a bytes
	hdma_usart2_tx.Init.Mode                = DMA_NORMAL;           //Normal: se detiene al terminar
	hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;     //Prioridad baja
	hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE; //Sin FIFO
	if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)                    //Configura el DMA de TX
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	__HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx); //Une el handle de la UART con el DMA de TX

	HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0); //NVIC: los dos DMA y USART2 con prioridad 2
	HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);         //Habilita la interrupcion del DMA de RX
	HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0); //Prioridad 2 para el DMA de TX
	HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);         //Habilita la interrupcion del DMA de TX
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);       //Prioridad 2, mas urgente que el heartbeat
	HAL_NVIC_EnableIRQ(USART2_IRQn);               //Habilita la interrupcion de USART2
}

/* La HAL la llama en la interrupcion cuando llega un bloque (IDLE o TC). Le
 * entrega el bloque lleno a la app y recibe en el otro si esta libre */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	uint8_t filled_index; //Bloque que se lleno
	uint8_t other_index;  //El otro bloque

	if ((huart->Instance == USART2) && //HT (medio buffer) no termina la recepcion, por eso se ignora
	    (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT))
	{
		filled_index = rx_dma_index;                //El bloque que se acaba de llenar
		other_index = (uint8_t)(1U - filled_index); //El otro bloque: 0 pasa a 1 y 1 a 0

		rx_block[filled_index].size = Size;  //Cuantos bytes tiene el bloque
		rx_block[filled_index].ready = true; //Desde ahora la app es la duena
		if (!rx_block[other_index].ready)    //El otro bloque esta libre?
		{
			rx_dma_index = other_index; //Se usa el otro bloque
			uart2_StartRx();            //Arranca la recepcion
		}
		else //Si no
		{
			rx_paused = true; //Los dos estan ocupados, uart2_Read() reinicia despues
			rx_pause_count++; //Una pausa mas
		}
	}
}

//La HAL la llama cuando el ultimo byte salio de USART2, libera la transmision
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2) //Es USART2?
	{
		tx_busy = false; //El DMA queda libre
	}
}

//La HAL la llama cuando USART2 reporta un error: lo anota y reinicia la recepcion
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2) //Es USART2?
	{
		rx_last_error = HAL_UART_GetError(huart);  //Guarda el codigo del error
		rx_error_count++;                          //Un error mas
		if (huart->gState == HAL_UART_STATE_READY) //La UART quedo libre (error de TX)?
		{
			tx_busy = false; //Un error de transmision tambien termina aqui
		}
		if (!rx_paused) //No esta en pausa?
		{
			uart2_StartRx(); //Todo error detiene la recepcion, se vuelve a arrancar
		}
	}
}
