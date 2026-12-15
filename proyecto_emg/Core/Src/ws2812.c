/*
 * ws2812.c
 * Valentina Lopera Urrego
 *
 * Driver de la tira de LEDs WS2812B por el MOSI del SPI1 (PA7) con DMA.
 *
 * COMO ENTIENDE LA TIRA UN BIT:
 *   La tira no tiene reloj: cada bit es un pulso en alto seguido de uno en bajo,
 *   y lo que importa es cuanto dura el alto (el bit completo dura unos 1.25 us).
 *
 *   bit 0:  ‾‾|____      alto 0.40 us (+-0.15)
 *   bit 1:  ‾‾‾‾|__      alto 0.80 us (+-0.15)
 *
 * COMO LO HAGO CON EL SPI:
 *   Uso solo el MOSI del SPI como generador de pulsos. Con SPI1 a 6.25 MHz
 *   (APB2 100 MHz / 16) cada bit de SPI dura 160 ns, entonces 8 bits de SPI
 *   (un byte) = 1.28 us = un bit de la tira:
 *
 *   bit 0 del LED -> 0xC0 = 11000000 (alto 2 x 160 = 320 ns, bajo 960 ns)
 *   bit 1 del LED -> 0xF8 = 11111000 (alto 5 x 160 = 800 ns, bajo 480 ns)
 *
 *   Con 0xE0 (alto 480 ns) la tira leia todos los bits como 1 y solo se veia
 *   blanco: 480 ns esta dentro de la tabla (0.4 us +-150 ns) pero muy cerca del
 *   limite de estos LEDs. Con 320 ns el 0 queda claro y sigue dentro de la tabla.
 *
 * ORDEN DE LOS DATOS:
 *   Cada LED recibe 24 bits en orden G, R, B (el bit mas significativo primero),
 *   o sea 24 bytes de SPI por LED. El primer LED se queda con sus 24 bits y pasa
 *   el resto por su pin DO al siguiente. El envio va por DMA (DMA2 Stream3 canal 3
 *   = SPI1_TX) para que no haya huecos entre bytes: un hueco en medio de un pulso
 *   alto cambiaria un 0 por un 1. Despues del ultimo byte el MOSI queda en bajo;
 *   mas de 50 us en bajo (reset) hacen que los LEDs muestren el color nuevo.
 *   El SCK (PA5) y el MISO (PA6) no se sacan al pin: solo se usa el MOSI (PA7).
 *
 * COMO ESTA CONECTADA:
 *   - Alimentacion de 5 V con un diodo 1N4007 en serie: la tira queda en ~4.3 V. La tira lee
 *     un 1 desde 0.7 x VDD; con 5 V serian 3.5 V y el 3.3 V del STM32 no alcanzaria. Con 4.3 V
 *     el umbral baja a ~3.0 V y el 3.3 V si se lee como 1.
 *   - GND propio: la corriente de los LEDs (hasta 60 mA cada uno) regresa por su propio cable
 *     hasta la Nucleo, para que no haga ruido en la tierra de la pantalla ni del EMG.
 *   - Condensador de 100 uF a la entrada: da los picos de corriente sin que caiga el 5 V.
 *   - Resistencia de 330 ohm en serie con el dato: suaviza el flanco y evita rebotes.
 *   - Pull-down interna en PA7: si el SPI no maneja el pin, queda en 0 y la tira no ve basura.
 */

#include <string.h>        //Para memset (llenar memoria con un valor)
#include "stm32f4xx_hal.h" //La HAL: HAL_SPI_Transmit_DMA
#include "ws2812.h"        //Las funciones publicas de este modulo y WS2812_LED_COUNT (4 LEDs)

#define WS_BYTES_PER_LED    24U                                      //Un byte de SPI por cada uno de los 24 bits del LED
#define WS_LEAD_BYTES       1U                                       //Un byte en 0 al inicio: el MOSI arranca en bajo
#define WS_TRAIL_BYTES      2U                                       //Dos bytes en 0 al final: el MOSI se queda en bajo
#define WS_BUF_SIZE         (WS_LEAD_BYTES + (WS2812_LED_COUNT * WS_BYTES_PER_LED) + WS_TRAIL_BYTES) //Total: 1 + 4 x 24 + 2 = 99 bytes
#define WS_CODE_ONE         0xF8U                                    //0b11111000: bit 1 del LED (alto 800 ns)
#define WS_CODE_ZERO        0xC0U                                    //0b11000000: bit 0 del LED (alto 320 ns)

static SPI_HandleTypeDef *ws_spi = NULL;     //El SPI que me pasa main.c (&hspi1). [Puntero: guarda la direccion de hspi1; NULL = todavia no tiene]
static uint8_t spi_buf[WS_BUF_SIZE];         //Los bytes ya convertidos (0xC0 / 0xF8) que lee el DMA
static uint8_t colors[WS2812_LED_COUNT][3];  //El color de cada LED, en orden G, R, B (4 filas x 3 columnas)
static uint8_t brightness = 64U;             //Brillo de 0 a 255 (main.c lo cambia con el comando bright)
static volatile bool spi_busy = false;       //true mientras el DMA esta enviando. volatile porque la cambia una interrupcion

static void ws2812_Encode(void);                                      //Prototipo: pasa colors a spi_buf (esta al final)

/* ws2812_Init: guarda el SPI y apaga la tira. SPI1 y su DMA ya los configuro init_SPI1()
 * en main.c (6.25 MHz, solo MOSI en PA7). main.c le pasa &hspi1 */
void ws2812_Init(SPI_HandleTypeDef *hspi) //[Puntero: hspi = direccion de la ficha del SPI1]
{
	ws_spi = hspi;       //Guardo la direccion del SPI para ws2812_Show. [Puntero: copio la direccion]
	ws2812_Clear();      //Todos los colores en negro
	(void)ws2812_Show(); //Lo mando: apaga la tira por si quedo prendida de antes
}

/* ws2812_TxDone: avisa que el envio termino. La llama HAL_SPI_TxCpltCallback en main.c
 * cuando el DMA y el SPI terminan */
void ws2812_TxDone(void) //[Interrupcion: se ejecuta dentro de la interrupcion del DMA2 Stream3]
{
	spi_busy = false; //El buffer queda libre para el siguiente envio
}

/* ws2812_SetPixel: guarda el color de un LED en la tabla. Se ve cuando se llama ws2812_Show */
void ws2812_SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b) //Guarda el color de un LED en la memoria
{
	if (index >= WS2812_LED_COUNT) //Ese LED no existe (solo hay 0 a 3)?
	{
		return; //Se ignora
	}
	colors[index][0] = g; //La tira recibe primero el verde
	colors[index][1] = r; //Luego el rojo
	colors[index][2] = b; //Y al final el azul
}

/* ws2812_GetPixel: devuelve el color guardado de un LED (sin el brillo).
 * La usa la pantalla en mode led. Devuelve por punteros porque son 3 valores */
void ws2812_GetPixel(uint16_t index, uint8_t *r, uint8_t *g, uint8_t *b) //[Puntero: r, g, b = direcciones de las variables donde dejo cada color]
{
	if (index >= WS2812_LED_COUNT) //Ese LED no existe?
	{
		*r = 0U; *g = 0U; *b = 0U; //Devuelvo negro. [Puntero: *r = escribo en la variable a la que apunta r]
		return;
	}
	*g = colors[index][0]; //Verde. [Puntero: *g]
	*r = colors[index][1]; //Rojo. [Puntero: *r]
	*b = colors[index][2]; //Azul. [Puntero: *b]
}

/* ws2812_Clear: pone todos los LEDs en negro (en la tabla, no en la tira) */
void ws2812_Clear(void) //Todos los LEDs en negro (en la memoria)
{
	memset(colors, 0, sizeof colors); //Los 12 bytes de colores en 0
}

/* ws2812_SetBrightness: guarda el brillo; se aplica al convertir a bytes */
void ws2812_SetBrightness(uint8_t level) //Guarda el brillo (0 a 255)
{
	brightness = level; //0 apaga todo, 255 es el maximo
}

/* ws2812_Show: si el DMA esta libre, convierte los colores en bytes de SPI y arranca el envio.
 * Devuelve false si el envio anterior no ha terminado (se intenta despues) */
bool ws2812_Show(void) //Manda los colores por SPI con DMA
{
	if (spi_busy) //El DMA todavia esta leyendo spi_buf?
	{
		return false; //No toco el buffer mientras se envia
	}
	ws2812_Encode(); //colors -> spi_buf (cada bit del LED pasa a un byte 0xC0 o 0xF8)
	spi_busy = true; //Lo marco antes de arrancar, porque la interrupcion de fin puede llegar muy rapido
	if (HAL_SPI_Transmit_DMA(ws_spi, spi_buf, (uint16_t)WS_BUF_SIZE) != HAL_OK) //Arranca el DMA: el saca los 99 bytes por MOSI sin la CPU. [Puntero: ws_spi y spi_buf (direccion del primer byte)] [Interrupcion: al terminar, la interrupcion del DMA lleva a HAL_SPI_TxCpltCallback]
	{
		spi_busy = false; //No arranco: lo libero para intentar la proxima vez
		return false;     //Aviso
	}
	return true; //Envio en camino
}

/* ws2812_Encode: pasa la tabla de colores a la cadena de bytes del SPI, aplicando el brillo.
 * Cada bit del LED se vuelve un byte de SPI */
static void ws2812_Encode(void) //Convierte los colores en bytes de SPI (un byte por bit)
{
	uint32_t pos = WS_LEAD_BYTES;          //Siguiente byte de spi_buf (empiezo despues del byte de inicio)
	uint16_t led;                          //LED actual (0 a 3)
	uint8_t channel;                       //Color actual: 0 = G, 1 = R, 2 = B
	uint8_t value;                         //El valor del color ya con el brillo
	int8_t bit;                            //Bit del color, del 7 al 0 (con signo para que el for pueda llegar a -1 y parar)

	memset(spi_buf, 0, sizeof spi_buf);           //Todo en 0: los bytes de inicio y fin quedan en bajo
	for (led = 0U; led < WS2812_LED_COUNT; led++) //Recorre los 4 LEDs
	{
		for (channel = 0U; channel < 3U; channel++) //Recorre G, R, B
		{
			value = (uint8_t)(((uint16_t)colors[led][channel] * brightness) / 255U); //Aplica el brillo: color x brillo / 255
			for (bit = 7; bit >= 0; bit--) //Del bit mas significativo al menos significativo
			{
				spi_buf[pos] = ((value >> bit) & 0x01U) ? WS_CODE_ONE : WS_CODE_ZERO; //Si el bit es 1 pongo 0xF8, si es 0 pongo 0xC0
				pos++; //Siguiente byte
			}
		}
	}
}
