/*
 ******************************************************************************
 * ETAPA 2 - recepción por interrupción. Valentina Lopera Urrego
 * (Taller V, 2026-S2)
 *
 * DESCRIPCIÓN DEL SISTEMA
 * USART2 recibe un byte por interrupción y no se pierde ninguno. Con los bytes
 * se arma una línea, se analiza y se ejecuta un comando: help, info,
 * blink <ms> y echo <texto>. (El comando pwm está en la tabla pero responde
 * que no está iniciado, porque esta etapa no llama a pwm_Init.)
 *
 * HARDWARE UTILIZADO
 * - Tarjeta Nucleo STM32F411RE, reloj interno HSI de 16 MHz.
 * - LED LD2 en PA5 (heartbeat, TIM2, 250 ms), el comando blink cambia su
 *   periodo.
 * - USART2 en PA2 (TX) y PA3 (RX), AF7, 115200 baudios 8N1, por el ST-LINK.
 *
 * FUNCIONAMIENTO
 * HAL_UART_Receive_IT pide un byte y vuelve de una. Cuando llega, la HAL llama
 * a HAL_UART_RxCpltCallback, que lo guarda en un ring buffer de 64 bytes (la
 * interrupción escribe en rx_head y app_Loop() lee en rx_tail) y pide el
 * siguiente. Si hay un error, HAL_UART_ErrorCallback lo anota y reinicia la
 * recepción. app_Loop() vacía el ring, line_AddByte() arma la línea (acepta
 * \r, \n o \r\n), cmdParser_Parse() la parte en palabras y commands_Execute()
 * responde. USART2 tiene prioridad 2, más urgente que el heartbeat (3). La
 * transmisión sigue siendo bloqueante.
 ******************************************************************************
 */

#include <stdbool.h>       //para poder usar bool, true y false
#include <stdio.h>         //para armar textos, snprintf escribe un texto dentro de una variable
#include <string.h>        //para medir un texto con strlen (cuantos caracteres tiene)
#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, timers, interrupciones)
#include "app.h"           //las funciones app_Init() y app_Loop() que llama el main
#include "system.h"        //Error_Handler(), por si algo falla
#include "cmd_parser.h"    //para partir la linea en palabras (cmdParser_Parse)
#include "commands.h"      //para ejecutar el comando escrito (commands_Execute)

#define TX_TIMEOUT_MS 100U //tiempo maximo que espera al transmitir
//tamano del ring buffer, tiene que ser potencia de dos
#define RX_RING_SIZE  64U
#define LINE_MAX_LEN  63U  //largo maximo de la linea, sin contar el '\0'

static UART_HandleTypeDef huart2;             //handle de USART2, guarda su configuracion y su estado
static uint8_t rx_byte;                       //aqui la HAL deja el byte que llega
static uint8_t rx_ring[RX_RING_SIZE];         //ring buffer, la interrupcion guarda aqui los bytes
static volatile uint16_t rx_head = 0U;        //por aqui escribe la interrupcion, solo ella lo cambia
static volatile uint16_t rx_tail = 0U;        //por aqui lee app_Loop(), solo el lo cambia
static volatile uint32_t rx_error_count = 0U; //cuantos errores de recepcion hubo
static volatile uint32_t rx_last_error = 0U;  //codigo del ultimo error

static char line[LINE_MAX_LEN + 1U]; //la linea que se esta escribiendo, +1 para el '\0'
static uint16_t line_len = 0U;       //cuantos caracteres lleva la linea
static bool line_too_long = false;   //true si la linea se paso del maximo

static void uart2_Init(void);                  //Prototipo: configura la UART
static void uart2_StartRx(void);               //Prototipo: arranca la recepcion
static void uart2_SendText(const char *text);  //Prototipo: envia o agrega un string
static void rx_ring_Put(uint8_t byte_to_put);  //Prototipo: mete un byte al ring
static bool rx_ring_Get(uint8_t *byte_to_get); //Prototipo: saca un byte del ring
static void line_AddByte(uint8_t new_byte);    //Prototipo: agrega un byte a la linea
static void line_Execute(void);                //Prototipo: ejecuta la linea terminada

//Configura la UART, manda el banner y arranca la primera recepcion
void app_Init(void)
{
	uart2_Init();                                              //Configura la UART
	uart2_SendText("\r\nStage 2: interrupt reception.\r\n> "); //Banner de la etapa 2
	uart2_StartRx();                                           //Arranca la recepcion
}

/* Saca los bytes que la interrupcion guardo en el ring, arma la linea y
 * avisa si hubo errores */
void app_Loop(void)
{
	static uint32_t reported_errors = 0U; //errores que ya se avisaron
	uint8_t byte_aux;                     //Byte recibido
	char msg[64];                         //Texto armado para los avisos

	/* Vaciando el ring, cada byte pasa a la linea. &byte_aux, se le pasa la
	 * direccion para que rx_ring_Get() deje ahi el byte */
	while (rx_ring_Get(&byte_aux)) //Mientras haya bytes en el ring
	{
		line_AddByte(byte_aux); //Pasa el byte a la linea
	}

	if (rx_error_count != reported_errors) //Avisando si la interrupcion vio errores de recepcion
	{
		reported_errors = rx_error_count; //Ya se avisaron estos errores
		(void)snprintf(msg, sizeof msg,   //Arma el aviso de error en msg
		               "\r\n[uart error 0x%02lX, reception restarted]\r\n",
		               (unsigned long)rx_last_error);
		uart2_SendText(msg); //Envia el texto armado
	}
}

/* Interrupcion de USART2, solo le pasa el evento a la HAL. El nombre sale de
 * la tabla del startup */
void USART2_IRQHandler(void)
{
	HAL_UART_IRQHandler(&huart2); //la HAL averigua que paso y llama al callback que toque
}

/* La HAL la llama dentro de la interrupcion cuando llega el byte que
 * pedimos. En la HAL es __weak, entonces definimos la nuestra con el mismo
 * nombre para que el enlazador use esta. Guarda el byte en el ring y pide el
 * siguiente */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	/* la flecha -> llega a un campo de lo que apunta el puntero, aqui
	 * Instance dice cual USART disparo el callback */
	if (huart->Instance == USART2) //Es USART2?
	{
		rx_ring_Put(rx_byte); //Mete el byte al ring
		uart2_StartRx();      //pidiendole a la HAL el siguiente byte
	}
}

/* La HAL la llama dentro de la interrupcion cuando USART2 reporta un error.
 * Anota el error y reinicia la recepcion */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2) //Es USART2?
	{
		rx_last_error = HAL_UART_GetError(huart); //HAL_UART_GetError da el codigo del error (0x08 es overrun)
		rx_error_count++;                         //Un error mas
		uart2_StartRx();                          //un overrun detiene la recepcion, hay que arrancarla otra vez
	}
}

//USART2 a 115200 8N1 en PA2 y PA3, con permiso para interrumpir a la CPU
static void uart2_Init(void)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura

	__HAL_RCC_USART2_CLK_ENABLE(); //Habilitando el reloj de USART2 y de GPIOA (sus pines)
	__HAL_RCC_GPIOA_CLK_ENABLE();  //Reloj de GPIOA

	/* Pines de la UART, PA2 (TX) y PA3 (RX) con AF7, pull-up porque la linea
	 * en reposo esta en alto */
	gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3; //Pines PA2 (TX) y PA3 (RX)
	gpio.Mode      = GPIO_MODE_AF_PP;         //Funcion alterna, push-pull
	gpio.Pull      = GPIO_PULLUP;             //Pull-up: la linea en reposo esta en alto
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

	/* NVIC, acepta las peticiones de USART2 con prioridad 2 (mas urgente que
	 * el heartbeat) */
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0); //Prioridad 2, mas urgente que el heartbeat
	HAL_NVIC_EnableIRQ(USART2_IRQn);         //Habilita la interrupcion de USART2
}

/* Le pide a la HAL recibir un byte por interrupcion en rx_byte, vuelve de
 * una y el byte llega despues por HAL_UART_RxCpltCallback() */
static void uart2_StartRx(void)
{
	/* HAL_BUSY es normal despues de un error de trama o ruido, la recepcion
	 * sigue activa. &rx_byte es la direccion donde la HAL deja el byte que
	 * llega */
	(void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1U); //Pide 1 byte por interrupcion, el (void) ignora el resultado
}

/* Envia un string y espera a que salga completo (bloqueante, igual que en la
 * etapa 1). text es un puntero (*) al primer caracter del string, no se
 * copia el string, solo se pasa donde empieza */
static void uart2_SendText(const char *text)
{
	(void)HAL_UART_Transmit(&huart2, (const uint8_t *)text, //Manda el string y espera a que salga (bloqueante)
	                        (uint16_t)strlen(text), TX_TIMEOUT_MS);
}

/* Ring buffer, lado del productor, se llama solo desde la interrupcion.
 * Guarda el byte en rx_head, si el ring esta lleno el byte se pierde */
static void rx_ring_Put(uint8_t byte_to_put)
{
	uint16_t next = (uint16_t)((rx_head + 1U) & (RX_RING_SIZE - 1U)); //Siguiente posicion, da la vuelta

	if (next != rx_tail) //si next llegara a rx_tail el ring estaria lleno
	{
		rx_ring[rx_head] = byte_to_put; //Guarda el byte en el ring
		rx_head = next;                 //Avanza la escritura
	}
}

/* Ring buffer, lado del consumidor, se llama solo desde app_Loop(). Copia el
 * byte mas viejo en *byte_to_get y devuelve false si el ring esta vacio.
 * byte_to_get es un puntero a la variable de quien llama, ahi se deja el
 * byte */
static bool rx_ring_Get(uint8_t *byte_to_get)
{
	if (rx_tail == rx_head) //misma posicion, no hay nada nuevo
	{
		return false; //Devuelve false
	}
	/* el * de adelante entra a lo que apunta el puntero, asi el byte queda
	 * en la variable de quien llamo */
	*byte_to_get = rx_ring[rx_tail];
	rx_tail = (uint16_t)((rx_tail + 1U) & (RX_RING_SIZE - 1U)); //Avanza la lectura, da la vuelta al final
	return true;                                                //Devuelve true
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
		/* &new_byte es la direccion del byte para transmitirlo */
		(void)HAL_UART_Transmit(&huart2, &new_byte, 1U, TX_TIMEOUT_MS); //Eco del caracter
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
		if (cmdParser_Parse(line, &cmd)) //false si la linea esta vacia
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
