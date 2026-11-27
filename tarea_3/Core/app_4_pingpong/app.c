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

#include <stdbool.h>       //para poder usar bool, true y false
#include <stdio.h>         //para armar textos, snprintf escribe un texto dentro de una variable
#include <string.h>        //para medir un texto (strlen) y copiar bytes (memcpy)
#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, timers, interrupciones)
#include "app.h"           //las funciones app_Init() y app_Loop() que llama el main
#include "system.h"        //Error_Handler(), por si algo falla
#include "cmd_parser.h"    //para partir la linea en palabras (cmdParser_Parse)
#include "commands.h"      //para ejecutar el comando escrito (commands_Execute)
#include "pwm.h"           //para arrancar el PWM y cambiar el ciclo de trabajo

//pequeno a proposito, las rafagas largas igual se parten en dos
#define RX_BLOCK_SIZE 32U
#define TX_BUF_SIZE   256U //tamano de los buffers de transmision
#define LINE_MAX_LEN  63U  //la linea de comando mas larga, sin el '\0'

//Un bloque de recepcion, tiene los bytes, cuantos llegaron y de quien es
typedef struct
{
	uint8_t data[RX_BLOCK_SIZE]; //el DMA escribe aqui los bytes recibidos
	volatile uint16_t size;      //bytes recibidos, vale cuando ready es true
	volatile bool ready;         //true, el bloque es de app_Loop(). false, es del DMA
} rx_block_t;

static rx_block_t rx_block[2];                //los dos bloques, A (0) y B (1)
static volatile uint8_t rx_dma_index = 0U;    //el bloque que el DMA esta llenando ahora
static volatile bool rx_paused = false;       //true cuando los dos bloques estan ocupados, no hay recepcion
static volatile uint32_t rx_pause_count = 0U; //cuantas pausas ha habido

static UART_HandleTypeDef huart2;             //handle de USART2
static DMA_HandleTypeDef hdma_usart2_rx;      //handle del DMA de recepcion, static porque la HAL guarda un puntero a el
static DMA_HandleTypeDef hdma_usart2_tx;      //handle del DMA de transmision
static volatile uint32_t rx_error_count = 0U; //Cuantos errores de recepcion hubo
static volatile uint32_t rx_last_error = 0U;  //Codigo del ultimo error

static uint8_t tx_fill[TX_BUF_SIZE]; //aqui se va agregando el texto por enviar
static uint16_t tx_fill_len = 0U;    //cuanto texto hay esperando en tx_fill
/* el DMA lee de aqui mientras envia, static porque el DMA lo sigue usando
 * despues de volver */
static uint8_t tx_dma_buf[TX_BUF_SIZE]; //El DMA lee de aqui mientras envia
static volatile bool tx_busy = false;   //true mientras el DMA esta enviando

static char line[LINE_MAX_LEN + 1U]; //la linea que se esta escribiendo, +1 para el '\0'
static uint16_t line_len = 0U;       //Cuantos caracteres lleva la linea
static bool line_too_long = false;   //true si la linea se paso

static void uart2_Init(void);                                      //Prototipo: configura la UART
static void uart2_StartRx(void);                                   //Prototipo: arranca la recepcion
static void uart2_SendText(const char *text);                      //Prototipo: envia o agrega un string
static void uart2_SendBytes(const uint8_t *data, uint16_t length); //Prototipo: agrega bytes al texto por enviar
static void uart2_Flush(void);                                     //Prototipo: empieza a enviar el texto en espera
static void line_AddByte(uint8_t new_byte);                        //Prototipo: agrega un byte a la linea
static void line_Execute(void);                                    //Prototipo: ejecuta la linea terminada

/* Configura la UART y el PWM, deja el banner listo para enviar y arranca la
 * recepcion */
void app_Init(void)
{
	uart2_Init();                                              //Configura la UART
	pwm_Init();                                                //la salida PWM, en 0 %
	uart2_SendText("\r\nStage 4: ping-pong reception.\r\n> "); //Banner de la etapa 4
	uart2_StartRx();                                           //Arranca la recepcion
}

/* Usa el siguiente bloque cuando el DMA ya lo termino, lo devuelve y
 * reinicia la recepcion si estaba en pausa */
void app_Loop(void)
{
	static uint8_t read_index = 0U;       //bloque que le toca leer a app_Loop()
	static uint32_t reported_errors = 0U; //Errores que ya se avisaron
	static uint32_t reported_pauses = 0U; //Pausas que ya se avisaron
	char msg[64];                         //Texto armado para los avisos
	bool restart_aux;                     //Si estaba en pausa y hay que reiniciar la recepcion
	uint16_t i;                           //Contador del recorrido

	if (rx_block[read_index].ready) //Usando el siguiente bloque, si el DMA ya lo termino
	{
		/* Cada byte del bloque pasa por el mismo armador de lineas, asi un
		 * comando partido entre dos bloques se vuelve a armar */
		for (i = 0U; i < rx_block[read_index].size; i++) //Recorre los bytes del bloque
		{
			line_AddByte(rx_block[read_index].data[i]); //Pasa el byte a la linea
		}

		/* Devolviendo el bloque, con las interrupciones apagadas para que el
		 * callback no se meta en el medio */
		__disable_irq();                    //Apaga las interrupciones un momento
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

	if (rx_error_count != reported_errors) //Avisando lo que vieron las interrupciones
	{
		reported_errors = rx_error_count; //Ya se avisaron estos errores
		(void)snprintf(msg, sizeof msg,   //Arma el aviso de error en msg
		               "\r\n[uart error 0x%02lX, reception restarted]\r\n",
		               (unsigned long)rx_last_error);
		uart2_SendText(msg); //Envia el texto armado
	}
	if (rx_pause_count != reported_pauses) //Hay pausas nuevas?
	{
		reported_pauses = rx_pause_count; //Ya se avisaron estas pausas
		uart2_SendText(                   //Avisa que se perdieron datos
			"\r\n[reception paused: both blocks busy, data lost]\r\n");
	}

	uart2_Flush(); //Empezando a enviar el texto que esta esperando
}

//Interrupcion de USART2, IDLE, errores y fin de una transmision
void USART2_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart2); //La HAL atiende lo que paso en USART2
}

/* Interrupcion del DMA1 stream 5, bloque lleno (TC) y errores del DMA de
 * recepcion */
void DMA1_Stream5_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_rx); //La HAL atiende el DMA de recepcion
}

//Interrupcion del DMA1 stream 6, aqui avisa su avance el stream de transmision
void DMA1_Stream6_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_tx); //La HAL atiende el DMA de transmision
}

/* La HAL la llama justo antes de escribir los registros de la USART, dentro
 * de HAL_UART_Init. Junta todo el hardware de USART2, relojes, pines, los
 * dos DMA y el NVIC. huart es un puntero al handle de la UART que disparo el
 * callback */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura

	if (huart->Instance != USART2) //No es USART2? entonces no hace nada
	{
		return; //Sale de la funcion
	}

	__HAL_RCC_USART2_CLK_ENABLE(); //Habilitando el reloj de USART2, GPIOA (sus pines) y el controlador DMA1
	__HAL_RCC_GPIOA_CLK_ENABLE();  //Reloj de GPIOA
	__HAL_RCC_DMA1_CLK_ENABLE();   //Reloj del controlador DMA1

	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3; //Pines de la UART: PA2 (TX) y PA3 (RX) con AF7
	gpio.Mode      = GPIO_MODE_AF_PP;         //Funcion alterna, push-pull
	gpio.Pull      = GPIO_PULLUP;             //Pull-up: la linea en reposo esta en alto
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;    //Velocidad alta, para 115200
	gpio.Alternate = GPIO_AF7_USART2;         //Funcion alterna 7: USART2
	/* GPIOA es un puntero a los registros del puerto y &gpio la direccion de
	 * la estructura con la configuracion del pin */
	HAL_GPIO_Init(GPIOA, &gpio); //Aplica la configuracion al puerto GPIOA

	/* DMA de recepcion: el stream 5 canal 4 es la linea de peticion de USART2_RX */
	hdma_usart2_rx.Instance                 = DMA1_Stream5;         //Stream 5 del DMA1
	hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;        //Canal 4
	hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY; //del registro de datos de la UART a memoria
	hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;     //siempre el mismo registro de datos
	hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;      //una posicion mas del buffer en cada byte
	hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;  //Periferico de a bytes
	hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;  //Memoria de a bytes
	hdma_usart2_rx.Init.Mode                = DMA_NORMAL;           //Normal: se detiene al llenarse
	hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;    //Prioridad alta
	hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE; //Sin FIFO
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)                    //&hdma_usart2_rx es la direccion del handle del DMA
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	/* el handle de la UART conoce su DMA de recepcion. la HAL guarda en el
	 * handle de la UART la direccion de hdma_usart2_rx, por eso es static */
	__HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx); //Une el handle de la UART con el DMA de RX

	/* DMA de transmision, el stream 6 canal 4 es la linea de peticion de
	 * USART2_TX */
	hdma_usart2_tx.Instance                 = DMA1_Stream6;         //Stream 6 del DMA1
	hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;        //Canal 4
	hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH; //de memoria al registro de datos de la UART
	hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;     //Siempre el mismo registro de datos
	hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;      //Una posicion mas del buffer en cada byte
	hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;  //Periferico de a bytes
	hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;  //Memoria de a bytes
	hdma_usart2_tx.Init.Mode                = DMA_NORMAL;           //Normal: se detiene al terminar
	hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;     //Prioridad baja
	hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE; //Sin FIFO
	if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)                    //Configura el DMA de TX, si falla no sigue
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	__HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx); //el handle de la UART conoce su DMA de transmision

	HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0); //NVIC, los dos DMA y USART2, todos con prioridad 2
	HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);         //Habilita la interrupcion del DMA de RX
	HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0); //Prioridad 2 para el DMA de TX
	HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);         //Habilita la interrupcion del DMA de TX
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);       //Prioridad 2, mas urgente que el heartbeat
	HAL_NVIC_EnableIRQ(USART2_IRQn);               //Habilita la interrupcion de USART2
}

/* La HAL la llama dentro de la interrupcion cuando llega un bloque (IDLE o
 * TC). Le entrega el bloque lleno a app_Loop() y recibe en el otro si esta
 * libre */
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
		rx_block[filled_index].ready = true; //desde ahora app_Loop() es el dueno
		if (!rx_block[other_index].ready)    //El otro bloque esta libre?
		{
			rx_dma_index = other_index; //el otro bloque esta libre, se usa
			uart2_StartRx();            //Arranca la recepcion
		}
		else //Si no
		{
			rx_paused = true; //los dos estan ocupados, app_Loop() reinicia despues
			rx_pause_count++; //Una pausa mas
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
	if (huart->Instance == USART2) //Es USART2?
	{
		tx_busy = false; //El DMA queda libre
	}
}

/* La HAL la llama dentro de la interrupcion cuando USART2 reporta un error.
 * Anota el error y, si la recepcion no esta en pausa, la reinicia */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2) //Es USART2?
	{
		rx_last_error = HAL_UART_GetError(huart);  //Guarda el codigo del error
		rx_error_count++;                          //Un error mas
		if (huart->gState == HAL_UART_STATE_READY) //La UART quedo libre (error de TX)?
		{
			tx_busy = false; //un error de transmision tambien termina aqui
		}
		if (!rx_paused) //No esta en pausa?
		{
			uart2_StartRx(); //todo error detiene la recepcion
		}
	}
}

/* Llena el handle de USART2 y llama a HAL_UART_Init(), que llama a
 * HAL_UART_MspInit() */
static void uart2_Init(void)
{
	huart2.Instance          = USART2;               //La UART es USART2
	huart2.Init.BaudRate     = 115200U;              //115200 baudios
	huart2.Init.WordLength   = UART_WORDLENGTH_8B;   //8 bits de datos
	huart2.Init.StopBits     = UART_STOPBITS_1;      //1 bit de parada
	huart2.Init.Parity       = UART_PARITY_NONE;     //Sin paridad
	huart2.Init.Mode         = UART_MODE_TX_RX;      //Transmite y recibe
	huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;  //Sin control de flujo
	huart2.Init.OverSampling = UART_OVERSAMPLING_16; //Sobremuestreo x16
	/* &huart2 es la direccion del handle (un puntero), asi la HAL puede leer
	 * y escribir su configuracion */
	if (HAL_UART_Init(&huart2) != HAL_OK) //Aplica la config de la UART
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
}

/* Arranca la recepcion por DMA en el bloque rx_dma_index, hasta la linea
 * IDLE o hasta que el bloque se llene. La HAL prende sola la interrupcion de
 * medio buffer (HT), aqui se apaga */
static void uart2_StartRx(void)
{
	/* rx_block[...].data es un arreglo, ya es un puntero a su primer byte,
	 * ahi escribe el DMA */
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data, //Arranca el DMA con IDLE en el bloque
	                                 RX_BLOCK_SIZE) == HAL_OK)
	{
		__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT); //Apaga la interrupcion de medio buffer (HT)
	}
}

/* Agrega bytes al texto que espera para enviarse y vuelve de una. Si no
 * caben, se descarta todo el pedazo, nada espera y nada se corta. data es un
 * puntero al primer byte que se quiere enviar */
static void uart2_SendBytes(const uint8_t *data, uint16_t length)
{
	if (length > (TX_BUF_SIZE - tx_fill_len)) //No cabe en tx_fill?
	{
		return; //Sale de la funcion
	}
	/* memcpy copia bytes y no se detiene en el '\0'. &tx_fill[tx_fill_len]
	 * es la direccion del primer sitio libre de tx_fill, memcpy copia desde
	 * data hasta ahi */
	memcpy(&tx_fill[tx_fill_len], data, length);    //Copia los bytes al final de tx_fill
	tx_fill_len = (uint16_t)(tx_fill_len + length); //Ahora hay mas texto en espera
}

//Agrega un string al texto que espera para enviarse (mira uart2_SendBytes())
static void uart2_SendText(const char *text)
{
	/* (const uint8_t *)text es un cast, el mismo puntero visto como bytes */
	uart2_SendBytes((const uint8_t *)text, (uint16_t)strlen(text)); //Manda el string como bytes
}

/* Se llama al final de cada app_Loop(). Si el DMA esta libre y hay texto
 * esperando, lo copia a tx_dma_buf y arranca el DMA, asi app_Loop() puede
 * seguir agregando texto */
static void uart2_Flush(void)
{
	if ((!tx_busy) && (tx_fill_len > 0U)) //DMA libre y hay texto esperando?
	{
		memcpy(tx_dma_buf, tx_fill, tx_fill_len); //Pasa el texto en espera al buffer del DMA
		tx_busy = true;                           //primero esto, el callback puede ser muy rapido
		/* arranca el DMA y vuelve de una. tx_dma_buf es un arreglo, ya es un
		 * puntero a su primer byte, de ahi lee el DMA mientras envia */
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

/* Agrega un byte a la linea y le hace eco. Enter (\r, \n o \r\n) termina la
 * linea y llama a line_Execute() */
static void line_AddByte(uint8_t new_byte)
{
	static uint8_t previous_byte = 0U; //el byte anterior, sirve para detectar el \r\n

	if ((new_byte == '\n') && (previous_byte == '\r')) //Es el \n de un \r\n?
	{
		previous_byte = new_byte; //Recuerda este byte
		return;                   //segunda parte del \r\n, ya se atendio
	}
	previous_byte = new_byte; //Recuerda este byte

	if ((new_byte == '\r') || (new_byte == '\n')) //fin de linea
	{
		uart2_SendText("\r\n"); //Baja a la linea siguiente
		line_Execute();         //Ejecuta la linea
		uart2_SendText("> ");   //Muestra el prompt
	}
	else if (line_len < LINE_MAX_LEN) //Todavia cabe en la linea?
	{
		line[line_len] = (char)new_byte; //Guarda el caracter en la linea
		line_len++;                      //Una letra mas
		/* &new_byte es la direccion del byte, asi se copia a tx_fill */
		uart2_SendBytes(&new_byte, 1U); //Eco, se agrega al texto por enviar
	}
	else //Si no
	{
		line_too_long = true; //sigue leyendo pero rechaza la linea
	}
}

/* Convierte la linea en string C, la analiza, ejecuta el comando y la vacia
 * para la siguiente. Si la linea esta vacia no hace nada */
static void line_Execute(void)
{
	cmd_t cmd;      //Comando ya analizado
	char reply[96]; //Respuesta del comando

	if (line_too_long) //La linea se paso?
	{
		uart2_SendText("error: line too long\r\n"); //Avisa que la linea se paso
	}
	else //Si no
	{
		/* line es un arreglo, al pasarlo a una funcion se manda como puntero
		 * a su primer caracter */
		line[line_len] = '\0'; //ahora si es un string C
		/* &cmd es la direccion de la estructura que la funcion va a llenar */
		if (cmdParser_Parse(line, &cmd)) //false para una linea vacia
		{
			/* reply es un arreglo y se pasa como puntero a su primer
			 * caracter, ahi se escribe la respuesta */
			commands_Execute(&cmd, reply, sizeof reply); //Ejecuta el comando y llena reply
			uart2_SendText(reply);                       //Envia la respuesta
			uart2_SendText("\r\n");                      //Baja a la linea siguiente
		}
	}
	line_len = 0U;         //La linea queda vacia
	line_too_long = false; //Ya no esta pasada
}
