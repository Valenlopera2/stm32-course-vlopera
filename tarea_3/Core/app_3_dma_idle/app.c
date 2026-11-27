/*
 ******************************************************************************
 * ETAPA 3 - DMA y línea IDLE. Valentina Lopera Urrego (Taller V, 2026-S2)
 *
 * DESCRIPCIÓN DEL SISTEMA
 * La recepción la hace el DMA sin la CPU, y la línea IDLE avisa cuando
 * terminó una ráfaga. En esta etapa solo se imprime cada bloque recibido, por
 * ejemplo [IDLE 11 bytes] 'hello world'. Los comandos vuelven en la etapa 4.
 *
 * HARDWARE UTILIZADO
 * - Tarjeta Nucleo STM32F411RE, reloj interno HSI de 16 MHz.
 * - LED LD2 en PA5 (heartbeat, TIM2, 250 ms).
 * - USART2 en PA2 (TX) y PA3 (RX), AF7, 115200 baudios 8N1, por el ST-LINK.
 * - DMA1 stream 5, canal 4 (USART2_RX), buffer de 32 bytes.
 *
 * FUNCIONAMIENTO
 * HAL_UART_MspInit() junta el hardware de USART2: relojes, pines, DMA y NVIC.
 * HAL_UARTEx_ReceiveToIdle_DMA arranca el DMA y la interrupción IDLE. El
 * bloque termina con IDLE (la línea quedó en alto una trama) o con TC (el
 * buffer se llenó), y HT (medio buffer) se apaga. La HAL llama a
 * HAL_UARTEx_RxEventCallback, que anuncia el bloque con rx_event_ready y
 * reinicia la recepción. Hay dos vectores, USART2_IRQHandler (IDLE y errores)
 * y DMA1_Stream5_IRQHandler (buffer lleno). Con un solo buffer, si app_Loop()
 * tarda en imprimir, el DMA lo sobrescribe, y una ráfaga de más de 32 bytes se
 * parte en dos bloques. Eso lo arregla la etapa 4.
 ******************************************************************************
 */

#include <stdbool.h>       //para poder usar bool, true y false
#include <stdio.h>         //para armar textos, snprintf escribe un texto dentro de una variable
#include <string.h>        //para medir un texto con strlen (cuantos caracteres tiene)
#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, timers, interrupciones)
#include "app.h"           //las funciones app_Init() y app_Loop() que llama el main
#include "system.h"        //Error_Handler(), por si algo falla

#define TX_TIMEOUT_MS 100U //tiempo maximo que espera al transmitir
//pequeno a proposito, asi es facil llenarlo en los experimentos
#define RX_DMA_SIZE   32U

static UART_HandleTypeDef huart2;             //handle de USART2
static DMA_HandleTypeDef hdma_usart2_rx;      //handle del DMA de recepcion, static porque la HAL guarda un puntero a el
static uint8_t rx_dma_buf[RX_DMA_SIZE];       //el DMA escribe aqui los bytes recibidos
static volatile bool rx_event_ready = false;  //la deja el callback y la baja app_Loop()
static volatile uint16_t rx_event_size = 0U;  //cuantos bytes tiene el bloque
static volatile uint32_t rx_event_type = 0U;  //por que termino el bloque (IDLE, TC o HT)
static volatile uint32_t rx_error_count = 0U; //Cuantos errores de recepcion hubo
static volatile uint32_t rx_last_error = 0U;  //Codigo del ultimo error

static void uart2_Init(void);                                           //Prototipo: configura la UART
static void uart2_StartRx(void);                                        //Prototipo: arranca la recepcion
static void uart2_SendText(const char *text);                           //Prototipo: envia o agrega un string
static void print_Block(uint32_t event_type, uint16_t size);            //Prototipo: imprime un bloque recibido
static void event_Name(uint32_t event_type, char *name, size_t name_size); //Prototipo: nombre del evento de recepcion

//Configura la UART, manda el banner y arranca la primera recepcion
void app_Init(void)
{
	uart2_Init();                                                     //Configura la UART
	uart2_SendText("\r\nStage 3: DMA reception, ended by IDLE.\r\n"); //Banner de la etapa 3
	uart2_StartRx();                                                  //Arranca la recepcion
}

/* Si el callback dejo un bloque lo reclama y lo imprime, tambien avisa si
 * hubo errores de recepcion */
void app_Loop(void)
{
	static uint32_t reported_errors = 0U; //Errores que ya se avisaron
	uint16_t size_aux;                    //Cuantos bytes tiene el bloque
	uint32_t type_aux;                    //Por que termino el bloque
	char msg[64];                         //Texto armado para los avisos

	if (rx_event_ready) //Hay un bloque nuevo?
	{
		__disable_irq();          //reclamando el evento, asi ningun callback lo cambia en medio
		size_aux = rx_event_size; //Copia cuantos bytes llegaron
		type_aux = rx_event_type; //Copia por que termino
		rx_event_ready = false;   //Ya se reclamo el evento
		__enable_irq();           //Las vuelve a encender

		print_Block(type_aux, size_aux); //Imprime el bloque
	}

	if (rx_error_count != reported_errors) //Hay errores nuevos?
	{
		reported_errors = rx_error_count; //Ya se avisaron estos errores
		(void)snprintf(msg, sizeof msg,   //Arma el aviso de error en msg
		               "\r\n[uart error 0x%02lX, reception restarted]\r\n",
		               (unsigned long)rx_last_error);
		uart2_SendText(msg); //Envia el texto armado
	}
}

//Lado de la interrupcion

//Interrupcion de USART2, aqui llegan la linea IDLE y los errores de recepcion
void USART2_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart2); //La HAL atiende lo que paso en USART2
}

/* Interrupcion del DMA1 stream 5, aqui llegan buffer lleno (TC) y los
 * errores del DMA. Sin esto la HAL no se entera de que el DMA termino */
void DMA1_Stream5_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_usart2_rx); //La HAL atiende el DMA de recepcion
}

/* La HAL la llama justo antes de escribir los registros de la USART, dentro
 * de HAL_UART_Init. En la HAL es __weak, definimos la nuestra. Junta todo el
 * hardware de USART2, relojes, pines, DMA y NVIC. huart es un puntero al
 * handle de la UART que disparo el callback */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura

	if (huart->Instance != USART2) //No es USART2? entonces no hace nada
	{
		return; //Sale de la funcion
	}

	__HAL_RCC_USART2_CLK_ENABLE(); //Habilitando el reloj de USART2, GPIOA (sus pines) y el controlador DMA1
	__HAL_RCC_GPIOA_CLK_ENABLE();  //Reloj de GPIOA
	/* tiene que ir antes de HAL_DMA_Init, si no el DMA ignora lo que se le
	 * escriba */
	__HAL_RCC_DMA1_CLK_ENABLE(); //Reloj del controlador DMA1

	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3; //Pines de la UART: PA2 (TX) y PA3 (RX) con AF7
	gpio.Mode      = GPIO_MODE_AF_PP;         //Funcion alterna, push-pull
	gpio.Pull      = GPIO_PULLUP;             //Pull-up: la linea en reposo esta en alto
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;    //Velocidad alta, para 115200
	gpio.Alternate = GPIO_AF7_USART2;         //Funcion alterna 7: USART2
	/* GPIOA es un puntero a los registros del puerto y &gpio la direccion de
	 * la estructura con la configuracion del pin */
	HAL_GPIO_Init(GPIOA, &gpio); //Aplica la configuracion al puerto GPIOA

	hdma_usart2_rx.Instance                 = DMA1_Stream5;   //DMA de recepcion, el stream 5 canal 4 es el de USART2_RX
	hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;        //Canal 4
	hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY; //del registro de datos de la UART a memoria
	hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;     //siempre el mismo registro de datos
	hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;      //una posicion mas del buffer en cada byte
	hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;  //Periferico de a bytes
	hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;  //Memoria de a bytes
	hdma_usart2_rx.Init.Mode                = DMA_NORMAL;           //se detiene al llenar el buffer
	hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;    //Prioridad alta
	hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE; //Sin FIFO
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)                    //&hdma_usart2_rx es la direccion del handle del DMA
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	/* el handle de la UART conoce su DMA (y al reves). la HAL guarda en el
	 * handle de la UART la direccion de hdma_usart2_rx, por eso es static */
	__HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx); //Une el handle de la UART con el DMA de RX

	/* NVIC: interrupcion del DMA (TC y errores) y de USART2 (IDLE y errores) */
	HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0); //Prioridad 2 para el DMA de RX
	HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);         //Habilita la interrupcion del DMA de RX
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);       //Prioridad 2, mas urgente que el heartbeat
	HAL_NVIC_EnableIRQ(USART2_IRQn);               //Habilita la interrupcion de USART2
}

/* La HAL la llama dentro de la interrupcion cuando llega un bloque (IDLE o
 * TC). Size es cuantos bytes hay ahora en rx_dma_buf. Anuncia el bloque y
 * reinicia la recepcion */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	/* la flecha -> llega a un campo de lo que apunta el puntero, aqui
	 * Instance dice cual USART disparo el callback */
	if (huart->Instance == USART2) //Es USART2?
	{
		rx_event_size = Size;                             //Guarda cuantos bytes llegaron
		rx_event_type = HAL_UARTEx_GetRxEventType(huart); //por que termino, IDLE, TC o HT
		rx_event_ready = true;                            //Avisa que hay un bloque
		uart2_StartRx();                                  //el DMA vuelve a llenar el mismo buffer desde el inicio
	}
}

/* La HAL la llama dentro de la interrupcion cuando USART2 reporta un error.
 * En modo DMA todo error detiene la recepcion, entonces se anota y se
 * reinicia */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2) //Es USART2?
	{
		rx_last_error = HAL_UART_GetError(huart); //Guarda el codigo del error
		rx_error_count++;                         //Un error mas
		uart2_StartRx();                          //Arranca la recepcion
	}
}

/* Llena el handle de USART2 y llama a HAL_UART_Init(), que llama a
 * HAL_UART_MspInit(). Aqui solo quedan los ajustes de la UART */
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

/* Arranca la recepcion por DMA en rx_dma_buf, hasta la linea IDLE o hasta
 * que el buffer se llene. La HAL prende sola la interrupcion de medio buffer
 * (HT), aqui se apaga */
static void uart2_StartRx(void)
{
	/* arranca el DMA y la interrupcion IDLE. rx_dma_buf es un arreglo, sin &
	 * ya es un puntero a su primer byte, ahi escribe el DMA */
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma_buf, //Arranca el DMA con IDLE en el buffer
	                                 RX_DMA_SIZE) == HAL_OK)
	{
		__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT); //Apaga la interrupcion de medio buffer (HT)
	}
}

/* Envia un string y espera a que salga completo (bloqueante). text es un
 * puntero (*) al primer caracter del string, no se copia el string, solo se
 * pasa donde empieza */
static void uart2_SendText(const char *text)
{
	(void)HAL_UART_Transmit(&huart2, (const uint8_t *)text, //Manda el string y espera a que salga (bloqueante)
	                        (uint16_t)strlen(text), TX_TIMEOUT_MS);
}

/* Imprime un bloque como [TIPO nn bytes] 'texto', lo que no se puede ver
 * (como el \r) sale como un punto */
static void print_Block(uint32_t event_type, uint16_t size)
{
	char name[5];                //espacio para "IDLE" mas el '\0'
	char text[RX_DMA_SIZE + 1U]; //Bytes del bloque como texto, +1 para el '\0'
	char msg[RX_DMA_SIZE + 32U]; //Texto final del bloque
	uint16_t i;                  //Contador del recorrido

	if (size > RX_DMA_SIZE) //El tamano se paso del buffer?
	{
		size = RX_DMA_SIZE; //nunca leer mas alla del buffer
	}
	for (i = 0U; i < size; i++) //Recorre los bytes del bloque
	{
		if ((rx_dma_buf[i] >= 0x20U) && (rx_dma_buf[i] < 0x7FU)) //Es imprimible?
		{
			text[i] = (char)rx_dma_buf[i]; //Imprimible: tal cual
		}
		else //Si no
		{
			text[i] = '.'; //No imprimible: un punto
		}
	}
	text[size] = '\0'; //Cierra el string

	/* name es un arreglo y se pasa como puntero a su primer caracter */
	event_Name(event_type, name, sizeof name);                 //Escribe el nombre en name
	(void)snprintf(msg, sizeof msg, "[%s %2u bytes] '%s'\r\n", //Arma el texto [TIPO nn bytes] 'texto'
	               name, (unsigned int)size, text);
	uart2_SendText(msg); //Envia el texto armado
}

/* Escribe el nombre del evento en name[]. El arreglo es de quien llama, asi
 * que sigue existiendo cuando vuelve. name es un puntero al primer caracter
 * de ese arreglo */
static void event_Name(uint32_t event_type, char *name, size_t name_size)
{
	switch (event_type) //Se decide por que termino el bloque
	{
	case HAL_UART_RXEVENT_IDLE:                  //Caso donde la linea quedo en reposo, termino la rafaga
		(void)snprintf(name, name_size, "IDLE"); //El nombre es IDLE
		break;                                   //Termina este caso
	case HAL_UART_RXEVENT_TC:                    //Caso donde se lleno el buffer
		(void)snprintf(name, name_size, "TC");   //El nombre es TC
		break;                                   //Termina este caso
	case HAL_UART_RXEVENT_HT:                    //Caso donde se lleno la mitad del buffer
		(void)snprintf(name, name_size, "HT");   //El nombre es HT
		break;                                   //Termina este caso
	default:                                     //Caso donde es cualquier otro valor
		(void)snprintf(name, name_size, "?");    //No se reconoce el evento, el nombre es ?
		break;                                   //Termina este caso
	}
}
