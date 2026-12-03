/*
 * ws2812.c
 * Los WS2812B no usan reloj: cada bit es un pulso en alto seguido de un
 * pulso en bajo, y lo que importa es cuanto dura el alto (periodo 1.25 us).
 *
 *   bit 0:  ‾‾|____      alto 0.40 us (+-0.15)
 *   bit 1:  ‾‾‾‾|__      alto 0.80 us (+-0.15)
 *
 * El truco que recomendo el profe: usar solo el MOSI del SPI como generador
 * de pulsos. Con SPI1 a 6.25 MHz (APB2 100 MHz / 16) cada bit de SPI dura
 * 160 ns, entonces 8 bits de SPI (un byte) = 1.28 us = un bit del WS2812:
 *
 *   bit 0 del LED -> 0xC0 = 11000000 (alto 2 x 160 = 320 ns, bajo 960 ns)
 *   bit 1 del LED -> 0xF8 = 11111000 (alto 5 x 160 = 800 ns, bajo 480 ns)
 *
 * Con 0xE0 (alto 480 ns) la tira leia todos los bits como 1 y solo se veia
 * blanco: 480 ns esta dentro de la tabla (0.4 us +-150 ns) pero muy cerca del
 * umbral de estos LEDs. Con 320 ns el 0 queda claro y sigue dentro de la tabla.
 *
 * Cada LED recibe 24 bits en orden G, R, B (el bit mas significativo
 * primero), o sea 24 bytes de SPI por LED. El envio va
 * por DMA (DMA2 stream 3 canal 3 = SPI1_TX) para que no haya huecos entre
 * bytes: un hueco en medio de un pulso alto cambiaria un 0 por un 1.
 * Despues del ultimo byte el MOSI queda en bajo; mas de 50 us en bajo
 * (reset) hacen que los LEDs muestren el color nuevo.
 * El SCK (PA5) y el MISO (PA6) no se sacan al pin: solo se usa el MOSI (PA7).
 * Autor: Valentina Lopera Urrego
 */

#include <string.h>        //para memset
#include "stm32f4xx_hal.h" //la libreria HAL de ST (SPI, DMA, GPIO)
#include "ws2812.h"        //las funciones publicas de este modulo

#define WS_BYTES_PER_LED    24U                                      //un byte de SPI por cada uno de los 24 bits del LED
#define WS_LEAD_BYTES       1U                                       //un byte en 0 al inicio: el MOSI arranca en bajo
#define WS_TRAIL_BYTES      2U                                       //dos bytes en 0 al final: el MOSI se queda en bajo
#define WS_BUF_SIZE         (WS_LEAD_BYTES + (WS2812_LED_COUNT * WS_BYTES_PER_LED) + WS_TRAIL_BYTES)
#define WS_CODE_ONE         0xF8U                                    //0b11111000: bit 1 del LED (alto 800 ns)
#define WS_CODE_ZERO        0xC0U                                    //0b11000000: bit 0 del LED (alto 320 ns)

static SPI_HandleTypeDef *ws_spi = NULL;     //handle de SPI1, lo configura main.c
static uint8_t spi_buf[WS_BUF_SIZE];         //lo que lee el DMA, ya codificado
static uint8_t colors[WS2812_LED_COUNT][3];  //color de cada LED en orden G, R, B
static uint8_t brightness = 64U;             //brillo global (64 de 255 para no pedir mucha corriente)
static volatile bool spi_busy = false;       //true mientras el DMA esta enviando

static void ws2812_Encode(void);                                      //Prototipo: pasa colors a spi_buf

/* Guarda el handle del SPI. SPI1 y su DMA ya los configuro init_SPI1() en
 * main.c (4 MHz, solo MOSI en PA7) */
void ws2812_Init(SPI_HandleTypeDef *hspi)
{
	ws_spi = hspi;       //Handle del SPI que va a usar ws2812_Show
	ws2812_Clear();      //Todos en negro
	(void)ws2812_Show(); //Apaga la tira por si quedo prendida de antes
}

//La llama HAL_SPI_TxCpltCallback (en main.c) cuando el DMA y el SPI terminaron
void ws2812_TxDone(void)
{
	spi_busy = false; //El buffer vuelve a estar libre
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

//Devuelve el color guardado de un LED (sin el brillo), lo usa la pantalla en modo LED
void ws2812_GetPixel(uint16_t index, uint8_t *r, uint8_t *g, uint8_t *b)
{
	if (index >= WS2812_LED_COUNT) //No existe ese LED?
	{
		*r = 0U; *g = 0U; *b = 0U;
		return;
	}
	*g = colors[index][0]; //Se guardan en orden G, R, B
	*r = colors[index][1];
	*b = colors[index][2];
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
	if (HAL_SPI_Transmit_DMA(ws_spi, spi_buf, (uint16_t)WS_BUF_SIZE) != HAL_OK) //Arranca el DMA
	{
		spi_busy = false; //No arranco, se intenta la proxima vez
		return false;     //Avisa
	}
	return true; //Envio en camino
}

/* Pasa la tabla de colores a la cadena de bits del SPI, aplicando el brillo.
 * Cada bit del LED se vuelve un byte de SPI */
static void ws2812_Encode(void)
{
	uint32_t pos = WS_LEAD_BYTES;          //siguiente byte de spi_buf, despues del byte de inicio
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
				spi_buf[pos] = ((value >> bit) & 0x01U) ? WS_CODE_ONE : WS_CODE_ZERO; //Un byte de SPI por bit
				pos++;
			}
		}
	}
}
