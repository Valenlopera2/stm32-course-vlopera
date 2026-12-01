/*
 * ws2812.c
 * Los WS2812B no usan reloj: cada bit es un pulso en alto seguido de un
 * pulso en bajo, y lo que importa es cuanto dura el alto (periodo 1.25 us).
 *
 *   bit 0:  ‾‾|____      alto 0.40 us (+-0.15)
 *   bit 1:  ‾‾‾‾|__      alto 0.80 us (+-0.15)
 *
 * El truco que recomendo el profe: usar solo el MOSI del SPI como generador
 * de pulsos. Con SPI1 a 4 MHz (16 MHz / 4) cada bit de SPI dura 0.25 us,
 * entonces 5 bits de SPI = 1.25 us = un bit del WS2812:
 *
 *   bit 0 del LED -> 11000 (alto 0.50 us, bajo 0.75 us)
 *   bit 1 del LED -> 11100 (alto 0.75 us, bajo 0.50 us)
 *
 * Cada LED recibe 24 bits en orden G, R, B (el bit mas significativo
 * primero), o sea 24 x 5 = 120 bits de SPI = 15 bytes por LED. El envio va
 * por DMA (DMA2 stream 3 canal 3 = SPI1_TX) para que no haya huecos entre
 * bytes: un hueco en medio de un pulso alto cambiaria un 0 por un 1.
 * Despues del ultimo byte el MOSI queda en bajo; mas de 50 us en bajo
 * (reset) hacen que los LEDs muestren el color nuevo.
 * El SCK (PA5) no se saca al pin: ahi esta LD2, el heartbeat.
 * Autor: Valentina Lopera Urrego
 */

#include <string.h>        //para memset
#include "stm32f4xx_hal.h" //la libreria HAL de ST (SPI, DMA, GPIO)
#include "ws2812.h"        //las funciones publicas de este modulo
#include "system.h"        //Error_Handler(), por si algo falla

#define WS_SPI_BITS_PER_BIT 5U                                       //bits de SPI por cada bit del LED
#define WS_BYTES_PER_LED    ((24U * WS_SPI_BITS_PER_BIT) / 8U)       //15 bytes de SPI por LED
#define WS_LEAD_BYTES       1U                                       //un byte en 0 al inicio: el MOSI arranca en bajo
#define WS_TRAIL_BYTES      2U                                       //dos bytes en 0 al final: el MOSI se queda en bajo
#define WS_BUF_SIZE         (WS_LEAD_BYTES + (WS2812_LED_COUNT * WS_BYTES_PER_LED) + WS_TRAIL_BYTES)
#define WS_CODE_ONE         0x1CU                                    //0b11100: bit 1 del LED
#define WS_CODE_ZERO        0x18U                                    //0b11000: bit 0 del LED

static SPI_HandleTypeDef hspi1;              //handle de SPI1
static DMA_HandleTypeDef hdma_spi1_tx;       //handle del DMA de transmision, static porque la HAL guarda un puntero a el
static uint8_t spi_buf[WS_BUF_SIZE];         //lo que lee el DMA, ya codificado
static uint8_t colors[WS2812_LED_COUNT][3];  //color de cada LED en orden G, R, B
static uint8_t brightness = 64U;             //brillo global (64 de 255 para no pedir mucha corriente)
static volatile bool spi_busy = false;       //true mientras el DMA esta enviando

static void ws2812_Encode(void);                                      //Prototipo: pasa colors a spi_buf
static void ws2812_PutBits(uint32_t *bit_pos, uint8_t code);          //Prototipo: escribe 5 bits en spi_buf

//Configura SPI1 como maestro, solo transmision, 4 MHz, y apaga la tira
void ws2812_Init(void)
{
	hspi1.Instance               = SPI1;                    //El periferico es SPI1 (bus APB2, 16 MHz)
	hspi1.Init.Mode              = SPI_MODE_MASTER;         //Maestro: el genera el reloj interno
	hspi1.Init.Direction         = SPI_DIRECTION_2LINES;    //Full duplex, pero solo se saca el MOSI
	hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;       //Bytes de 8 bits
	hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;        //Reloj en reposo en bajo (no importa, no se usa)
	hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;         //Fase 1 (tampoco importa)
	hspi1.Init.NSS               = SPI_NSS_SOFT;            //Sin pin de chip select
	hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4; //16 MHz / 4 = 4 MHz: 0.25 us por bit
	hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;        //Primero el bit mas significativo
	hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;      //Formato Motorola normal
	hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE; //Sin CRC
	hspi1.Init.CRCPolynomial     = 10U;                     //No se usa
	if (HAL_SPI_Init(&hspi1) != HAL_OK)                     //Aplica la configuracion (llama a HAL_SPI_MspInit)
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	ws2812_Clear();       //Todos en negro
	(void)ws2812_Show();  //Apaga la tira por si quedo prendida de antes
}

//Guarda el color de un LED, se ve cuando se llama ws2812_Show()
void ws2812_SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
	if (index >= WS2812_LED_COUNT) //No existe ese LED?
	{
		return; //Se ignora
	}
	colors[index][0] = g; //El WS2812 recibe primero el verde
	colors[index][1] = r; //Luego el rojo
	colors[index][2] = b; //Y al final el azul
}

//Todos los LEDs apagados (en memoria)
void ws2812_Clear(void)
{
	memset(colors, 0, sizeof colors); //Todos los colores en 0
}

//Brillo global, se aplica al codificar
void ws2812_SetBrightness(uint8_t level)
{
	brightness = level; //0 apaga todo, 255 es el maximo
}

/* Si el DMA esta libre, codifica los colores y arranca el envio. Devuelve
 * false si el envio anterior no ha terminado (la app lo intenta despues) */
bool ws2812_Show(void)
{
	if (spi_busy) //El DMA sigue leyendo spi_buf?
	{
		return false; //No se toca el buffer mientras se envia
	}
	ws2812_Encode(); //colors -> spi_buf
	spi_busy = true; //Primero esto, el callback puede ser muy rapido
	if (HAL_SPI_Transmit_DMA(&hspi1, spi_buf, (uint16_t)WS_BUF_SIZE) != HAL_OK) //Arranca el DMA
	{
		spi_busy = false; //No arranco, se intenta la proxima vez
		return false;     //Avisa
	}
	return true; //Envio en camino
}

/* Pasa la tabla de colores a la cadena de bits del SPI, aplicando el brillo.
 * Cada bit del LED se vuelve 5 bits de SPI */
static void ws2812_Encode(void)
{
	uint32_t bit_pos = WS_LEAD_BYTES * 8U; //posicion del siguiente bit en spi_buf, despues del byte de inicio
	uint16_t led;                          //LED actual
	uint8_t channel;                       //G, R o B
	uint8_t value;                         //valor del canal ya con el brillo
	int8_t bit;                            //bit del canal, del 7 al 0

	memset(spi_buf, 0, sizeof spi_buf);           //Todo en 0: los bytes de inicio y fin quedan en bajo
	for (led = 0U; led < WS2812_LED_COUNT; led++) //Recorre los LEDs
	{
		for (channel = 0U; channel < 3U; channel++) //G, R, B
		{
			value = (uint8_t)(((uint16_t)colors[led][channel] * brightness) / 255U); //Aplica el brillo
			for (bit = 7; bit >= 0; bit--) //Del bit mas significativo al menos significativo
			{
				ws2812_PutBits(&bit_pos, ((value >> bit) & 0x01U) ? WS_CODE_ONE : WS_CODE_ZERO); //5 bits de SPI
			}
		}
	}
}

//Escribe los 5 bits de code en spi_buf a partir de bit_pos (puede cruzar de un byte al siguiente)
static void ws2812_PutBits(uint32_t *bit_pos, uint8_t code)
{
	int8_t i; //bit del codigo, del 4 al 0

	for (i = (int8_t)(WS_SPI_BITS_PER_BIT - 1U); i >= 0; i--) //Del bit 4 al bit 0
	{
		if (((code >> i) & 0x01U) != 0U) //Este bit va en 1?
		{
			spi_buf[*bit_pos / 8U] |= (uint8_t)(0x80U >> (*bit_pos % 8U)); //Lo prende (el MSB sale primero)
		}
		(*bit_pos)++; //Siguiente bit
	}
}

//Interrupcion del DMA2 stream 3 (SPI1_TX)
void DMA2_Stream3_IRQHandler(void)
{
	HAL_DMA_IRQHandler(&hdma_spi1_tx); //La HAL atiende el DMA y llama a HAL_SPI_TxCpltCallback
}

//Interrupcion de SPI1 (solo errores en este proyecto)
void SPI1_IRQHandler(void)
{
	HAL_SPI_IRQHandler(&hspi1); //La HAL atiende el error
}

/* La HAL la llama dentro de HAL_SPI_Init: relojes, pin MOSI, DMA y NVIC */
void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura

	if (hspi->Instance != SPI1) //No es SPI1? entonces no hace nada
	{
		return; //Sale de la funcion
	}

	__HAL_RCC_SPI1_CLK_ENABLE();  //Reloj de SPI1
	__HAL_RCC_GPIOA_CLK_ENABLE(); //Reloj de GPIOA (el pin)
	__HAL_RCC_DMA2_CLK_ENABLE();  //Reloj del DMA2 (SPI1 esta en el DMA2)

	/* Configurando PA7 como SPI1_MOSI (AF5). Solo este pin: SCK y MISO no se usan */
	gpio.Pin       = GPIO_PIN_7;                //PA7 = D11 del conector Arduino
	gpio.Mode      = GPIO_MODE_AF_PP;           //Funcion alterna push-pull: empuja a 1 y a 0
	gpio.Pull      = GPIO_PULLDOWN;             //En bajo mientras el SPI no maneja el pin (los LEDs no ven basura)
	gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH; //Flancos rapidos, los tiempos son de cientos de ns
	gpio.Alternate = GPIO_AF5_SPI1;             //Funcion alterna 5: SPI1
	HAL_GPIO_Init(GPIOA, &gpio);                //Aplica la configuracion

	/* DMA de transmision: el stream 3 canal 3 es la linea de peticion de SPI1_TX */
	hdma_spi1_tx.Instance                 = DMA2_Stream3;         //Stream 3 del DMA2
	hdma_spi1_tx.Init.Channel             = DMA_CHANNEL_3;        //Canal 3
	hdma_spi1_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH; //De memoria al registro de datos del SPI
	hdma_spi1_tx.Init.PeriphInc           = DMA_PINC_DISABLE;     //Siempre el mismo registro DR
	hdma_spi1_tx.Init.MemInc              = DMA_MINC_ENABLE;      //Avanza en spi_buf
	hdma_spi1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;  //Periferico de a bytes
	hdma_spi1_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;  //Memoria de a bytes
	hdma_spi1_tx.Init.Mode                = DMA_NORMAL;           //Normal: se detiene al terminar
	hdma_spi1_tx.Init.Priority            = DMA_PRIORITY_HIGH;    //Alta: un retraso partiria un pulso
	hdma_spi1_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE; //Sin FIFO
	if (HAL_DMA_Init(&hdma_spi1_tx) != HAL_OK)                    //Configura el DMA
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
	__HAL_LINKDMA(hspi, hdmatx, hdma_spi1_tx); //Une el handle del SPI con su DMA de TX

	HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 1, 0); //Prioridad 1, por encima de la UART
	HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);         //Habilita la interrupcion del DMA
	HAL_NVIC_SetPriority(SPI1_IRQn, 1, 0);         //Prioridad 1 para los errores del SPI
	HAL_NVIC_EnableIRQ(SPI1_IRQn);                 //Habilita la interrupcion de SPI1
}

//La HAL la llama cuando el DMA termino y el SPI ya saco el ultimo bit
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
	if (hspi->Instance == SPI1) //Es SPI1?
	{
		spi_busy = false; //El buffer vuelve a estar libre
	}
}

//La HAL la llama si el SPI o su DMA reportan un error
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
	if (hspi->Instance == SPI1) //Es SPI1?
	{
		spi_busy = false; //Se libera para intentar de nuevo
	}
}
