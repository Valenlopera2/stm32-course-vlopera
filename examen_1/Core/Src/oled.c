/*
 * oled.c
 * Driver sencillo del SSD1306 128x64 por I2C.
 * Se dibuja en un framebuffer de 1024 bytes en la RAM del micro (un bit por
 * pixel) y despues se copia a la pantalla. La RAM del SSD1306 esta dividida
 * en 8 paginas de 8 filas: cada byte es una columna de 8 pixeles, con el
 * bit 0 arriba.
 *
 *        columna 0   columna 1  ...  columna 127
 * pag 0  [byte 0]    [byte 1]   ...  [byte 127]    filas 0..7
 * pag 1  [byte 128]  [byte 129] ...  [byte 255]    filas 8..15
 *  ...
 * pag 7  [byte 896]  ...             [byte 1023]   filas 56..63
 *
 * Cada transaccion I2C empieza con un byte de control: 0x00 dice que siguen
 * comandos y 0x40 que siguen datos para la RAM. Por eso se usa
 * HAL_I2C_Mem_Write con el byte de control en el lugar del "registro".
 * A 100 kHz una pagina (128 bytes) tarda unos 12 ms, por eso la app manda
 * una pagina por pasada del ciclo (oled_FlushStep) y nunca se queda 100 ms
 * bloqueada.
 * Autor: Valentina Lopera Urrego
 */

#include <stddef.h>   //para size_t
#include <string.h>   //para memset
#include "oled.h"     //las funciones publicas de este modulo
#include "stm32f4xx_hal.h" //HAL_I2C_Mem_Write
#include "font5x7.h"  //la fuente de las letras

#define OLED_CTRL_CMD  0x00U //byte de control: lo que sigue son comandos
#define OLED_CTRL_DATA 0x40U //byte de control: lo que sigue son datos para la RAM
#define OLED_TIMEOUT   30U   //ms maximos por transaccion I2C

static I2C_HandleTypeDef *oled_i2c = NULL;           //el bus I2C que se configuro en main.c
static uint8_t framebuffer[OLED_WIDTH * OLED_PAGES]; //un bit por pixel, 1024 bytes
static bool oled_present = false;                     //true si la pantalla contesto en oled_Init
static uint8_t flush_page = 0U;                       //siguiente pagina que manda oled_FlushStep

/* Secuencia de arranque del SSD1306 128x64 con bomba de carga interna */
static const uint8_t oled_init_cmds[] = {
	0xAE,       //Display apagado mientras se configura
	0xD5, 0x80, //Divisor del reloj del display, valor recomendado
	0xA8, 0x3F, //Multiplex: 64 filas (0x3F = 63)
	0xD3, 0x00, //Sin desplazamiento vertical
	0x40,       //La primera fila de la RAM es la fila 0 de la pantalla
	0x8D, 0x14, //Bomba de carga encendida (el modulo no trae fuente de 7 V)
	0x20, 0x02, //Modo de direccion por paginas
	0xA1,       //Columnas al reves: la columna 127 a la izquierda (asi queda derecha en los modulos comunes)
	0xC8,       //Filas al reves: barre de abajo hacia arriba (idem)
	0xDA, 0x12, //Configuracion de pines COM para 128x64
	0x81, 0xCF, //Contraste
	0xD9, 0xF1, //Periodo de precarga
	0xDB, 0x40, //Nivel de VCOMH
	0x2E,       //Sin scroll
	0xA4,       //Muestra lo que hay en la RAM
	0xA6,       //Normal (no invertido): 1 = pixel prendido
	0xAF,       //Display encendido
};

static bool oled_Command(const uint8_t *cmds, uint16_t len); //Prototipo: envia comandos
static bool oled_SendPage(uint8_t page);                     //Prototipo: envia una pagina del framebuffer

//Manda la secuencia de arranque y borra la pantalla. false si la pantalla no responde
bool oled_Init(I2C_HandleTypeDef *hi2c)
{
	oled_i2c = hi2c;                                                                       //Se guarda el handle del bus
	oled_present = HAL_I2C_IsDeviceReady(oled_i2c, OLED_ADDR << 1, 2U, OLED_TIMEOUT) == HAL_OK; //Contesta en 0x3C?
	if (!oled_present)                      //No contesto?
	{
		return false; //Sin pantalla la app sigue, solo no dibuja
	}
	oled_present = oled_Command(oled_init_cmds, (uint16_t)sizeof oled_init_cmds); //Manda la configuracion
	oled_Clear();    //Framebuffer en negro
	oled_FlushAll(); //Pantalla en negro
	return oled_present; //true si todo salio bien
}

//true si oled_Init() encontro la pantalla
bool oled_IsPresent(void)
{
	return oled_present; //Lo que quedo de oled_Init
}

//Borra el framebuffer, la pantalla cambia cuando se envia
void oled_Clear(void)
{
	memset(framebuffer, 0, sizeof framebuffer); //Todos los bits en 0
}

/* Prende o apaga un pixel. Fuera de la pantalla no hace nada, asi las
 * funciones de dibujo no tienen que revisar los bordes */
void oled_SetPixel(int16_t x, int16_t y, bool on)
{
	size_t index; //posicion del byte dentro del framebuffer
	uint8_t mask; //bit del pixel dentro del byte

	if ((x < 0) || (y < 0) || (x >= (int16_t)OLED_WIDTH) || (y >= (int16_t)OLED_HEIGHT)) //Fuera de la pantalla?
	{
		return; //Se ignora
	}
	index = ((size_t)(y / 8) * OLED_WIDTH) + (size_t)x; //pagina = y / 8, columna = x
	mask = (uint8_t)(1U << (y % 8));                    //fila dentro de la pagina = y % 8
	if (on) //Prender?
	{
		framebuffer[index] |= mask; //Pone el bit en 1
	}
	else //Apagar
	{
		framebuffer[index] &= (uint8_t)~mask; //Pone el bit en 0
	}
}

//Linea vertical de y0 a y1 (en cualquier orden)
void oled_DrawVLine(int16_t x, int16_t y0, int16_t y1)
{
	int16_t y;     //fila actual
	int16_t y_aux; //para intercambiar

	if (y0 > y1) //Vienen al reves?
	{
		y_aux = y0; //Se intercambian
		y0 = y1;
		y1 = y_aux;
	}
	for (y = y0; y <= y1; y++) //Recorre las filas
	{
		oled_SetPixel(x, y, true); //Prende el pixel
	}
}

//Linea horizontal de x0 a x1; dotted = 1 continua, 2 un pixel si y otro no...
void oled_DrawHLine(int16_t x0, int16_t x1, int16_t y, uint8_t dotted)
{
	int16_t x; //columna actual

	if (dotted == 0U) //0 no tiene sentido
	{
		dotted = 1U; //Se toma como continua
	}
	for (x = x0; x <= x1; x += (int16_t)dotted) //Recorre las columnas saltando de a dotted
	{
		oled_SetPixel(x, y, true); //Prende el pixel
	}
}

/* Dibuja un caracter con la esquina de arriba a la izquierda en (x, y). Con
 * scale cada pixel de la fuente se vuelve un cuadrado de scale x scale */
void oled_DrawChar(int16_t x, int16_t y, char c, uint8_t scale)
{
	uint8_t col;   //columna de la fuente (0 a 4)
	uint8_t row;   //fila de la fuente (0 a 7)
	uint8_t bits;  //los 8 pixeles de una columna
	uint8_t dx;    //repeticion horizontal por la escala
	uint8_t dy;    //repeticion vertical por la escala

	if (((uint8_t)c < FONT_FIRST) || ((uint8_t)c > FONT_LAST)) //Caracter fuera de la tabla?
	{
		c = '?'; //Se dibuja un signo de pregunta
	}
	if (scale == 0U) //0 no tiene sentido
	{
		scale = 1U; //Se toma escala 1
	}
	for (col = 0U; col < FONT_WIDTH; col++) //Recorre las 5 columnas
	{
		bits = font5x7[(uint8_t)c - FONT_FIRST][col]; //Los pixeles de esta columna
		for (row = 0U; row < 8U; row++)               //Recorre las 8 filas
		{
			if ((bits & (1U << row)) != 0U) //Este pixel va prendido?
			{
				for (dx = 0U; dx < scale; dx++) //Lo repite scale veces a lo ancho
				{
					for (dy = 0U; dy < scale; dy++) //Y scale veces a lo alto
					{
						oled_SetPixel((int16_t)(x + (col * scale) + dx), (int16_t)(y + (row * scale) + dy), true);
					}
				}
			}
		}
	}
}

//Dibuja un texto, cada letra ocupa 6 * scale columnas (5 de la letra + 1 de espacio)
void oled_DrawString(int16_t x, int16_t y, const char *text, uint8_t scale)
{
	uint8_t i; //posicion dentro del texto

	for (i = 0U; (text[i] != '\0') && (i < 32U); i++) //Maximo 32 letras, nunca cabrian mas
	{
		oled_DrawChar((int16_t)(x + (i * 6 * scale)), y, text[i], scale); //Letra por letra
	}
}

/* Envia la siguiente pagina del framebuffer. Devuelve true cuando acaba de
 * mandar la ultima (la pagina 7), asi la app sabe que ya puede dibujar el
 * siguiente cuadro */
bool oled_FlushStep(void)
{
	if (!oled_present) //Sin pantalla?
	{
		return true; //No hay nada que esperar
	}
	(void)oled_SendPage(flush_page); //Una pagina, unos 12 ms a 100 kHz
	flush_page++;                    //La siguiente
	if (flush_page >= OLED_PAGES)    //Ya fueron las 8?
	{
		flush_page = 0U; //Vuelve a empezar
		return true;     //Cuadro completo
	}
	return false; //Faltan paginas
}

//Envia las 8 paginas de una vez, solo se usa al arrancar
void oled_FlushAll(void)
{
	uint8_t page; //pagina actual

	for (page = 0U; page < OLED_PAGES; page++) //Recorre las 8 paginas
	{
		(void)oled_SendPage(page); //La envia
	}
	flush_page = 0U; //El siguiente FlushStep empieza desde arriba
}

//Envia una lista de comandos con el byte de control 0x00
static bool oled_Command(const uint8_t *cmds, uint16_t len)
{
	return HAL_I2C_Mem_Write(oled_i2c, OLED_ADDR << 1, OLED_CTRL_CMD, I2C_MEMADD_SIZE_8BIT, //Control 0x00 y luego los comandos
	                         (uint8_t *)cmds, len, OLED_TIMEOUT) == HAL_OK;
}

/* Pone el puntero de la RAM al inicio de la pagina y manda sus 128 bytes */
static bool oled_SendPage(uint8_t page)
{
	uint8_t cmds[3]; //comandos para ubicarse en la pagina

	cmds[0] = (uint8_t)(0xB0U + page); //0xB0..0xB7: pagina
	cmds[1] = 0x00U;                   //Nibble bajo de la columna = 0
	cmds[2] = 0x10U;                   //Nibble alto de la columna = 0
	if (!oled_Command(cmds, 3U))       //Se ubica en la columna 0 de la pagina
	{
		return false; //No contesto
	}
	return HAL_I2C_Mem_Write(oled_i2c, OLED_ADDR << 1, OLED_CTRL_DATA, I2C_MEMADD_SIZE_8BIT, //Control 0x40 y los 128 bytes de la pagina
	                         &framebuffer[page * OLED_WIDTH], OLED_WIDTH, OLED_TIMEOUT) == HAL_OK;
}
