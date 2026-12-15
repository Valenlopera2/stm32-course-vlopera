/*
 * oled.c
 * Valentina Lopera Urrego
 *
 * Driver de la pantalla OLED SSD1306 de 128 x 64 pixeles por I2C1 (direccion 0x3C).
 *
 * COMO DIBUJO:
 *   No dibujo directo en la pantalla. Tengo una copia en la RAM del micro, el
 *   framebuffer, de 1024 bytes (un bit por pixel). Ahi dibujo letras y lineas,
 *   y cuando termino copio esa memoria a la pantalla.
 *
 * COMO ESTA ORGANIZADA LA MEMORIA DE LA PANTALLA:
 *   8 paginas de 8 filas cada una. Cada byte es una columna de 8 pixeles
 *   verticales, con el bit 0 arriba.
 *
 *        columna 0   columna 1  ...  columna 127
 * pag 0  [byte 0]    [byte 1]   ...  [byte 127]    filas 0..7
 * pag 1  [byte 128]  [byte 129] ...  [byte 255]    filas 8..15
 *  ...
 * pag 7  [byte 896]  ...             [byte 1023]   filas 56..63
 *
 * COMO SE LE HABLA (I2C):
 *   Cada mensaje empieza con un byte de control: 0x00 = lo que sigue son
 *   comandos, 0x40 = lo que sigue son pixeles para su memoria. Por eso uso
 *   HAL_I2C_Mem_Write poniendo el byte de control donde iria el "registro".
 *   A 100 kHz una pagina (128 bytes) tarda unos 12 ms, por eso la maquina de
 *   estados manda una pagina por vuelta del ciclo (oled_FlushStep) y nunca se
 *   queda bloqueada mandando la pantalla completa.
 *
 * COMO EVITO QUE LA PANTALLA SE QUEDE CONGELADA:
 *   Si un mensaje I2C falla (ruido, un NACK, el bus ocupado) y nadie se entera, los
 *   siguientes tambien fallan y la pantalla se queda quieta. Por eso:
 *     1. oled_FlushStep dice si la pagina salio (OLED_STEP_ERROR si no) y cuenta el error.
 *     2. Con un error, main.c deja de dibujar y hace la recuperacion: suelta el bus,
 *        reinicia el I2C1 y vuelve a llamar a oled_Init (secuencia de arranque completa).
 *     3. Cada 0.5 s main.c llama a oled_KeepAlive, que reenvia TODA la configuracion por si
 *        un pico de ruido la cambio, o si la pantalla se desconecto y se volvio a conectar
 *        tan rapido que el I2C no alcanzo a fallar (se reinicio apagada y con la configuracion
 *        de fabrica). Como cada cuadro manda las 8 paginas, la imagen vuelve en el siguiente
 *        cuadro: en menos de 0.5 s la pantalla queda bien sola.
 *   La pantalla va sola en el I2C1: nadie mas usa ese bus.
 */

#include <stddef.h>   //Para el tipo size_t (tamanos e indices)
#include <string.h>   //Para memset (llenar memoria con un valor)
#include "oled.h"     //Las funciones publicas de este modulo, el tamano y la direccion 0x3C
#include "stm32f4xx_hal.h" //La HAL: HAL_I2C_Mem_Write y HAL_I2C_IsDeviceReady
#include "font5x7.h"  //La tabla de letras: cada letra son 5 columnas de 8 pixeles

#define OLED_CTRL_CMD  0x00U //Byte de control: lo que sigue son comandos
#define OLED_CTRL_DATA 0x40U //Byte de control: lo que sigue son pixeles para la memoria
#define OLED_TIMEOUT   30U   //Milisegundos maximos que espero cada mensaje I2C (una pagina tarda ~12 ms a 100 kHz)

static I2C_HandleTypeDef *oled_i2c = NULL;           //El bus I2C que me pasa main.c (&hi2c1). [Puntero: guarda la direccion de hi2c1; NULL = todavia no tiene]
static uint8_t framebuffer[OLED_WIDTH * OLED_PAGES]; //La copia de la pantalla: 128 x 8 = 1024 bytes, un bit por pixel
static bool oled_present = false;                     //true si la pantalla contesto en oled_Init
static uint8_t flush_page = 0U;                       //La siguiente pagina que va a mandar oled_FlushStep (0 a 7)
static uint32_t oled_errors = 0U;                     //Mensajes I2C que han fallado (lo muestra el comando oled)
static bool text_on = true;                           //Color de las letras: true = prendidas (normal), false = apagadas (sobre un fondo relleno)

/* Secuencia de arranque del SSD1306 128x64 (comandos sacados del datasheet) */
static const uint8_t oled_init_cmds[] = { //const = es una tabla fija, queda en la flash
	0xAE,       //Pantalla apagada mientras la configuro
	0xD5, 0xF0, //Reloj interno al maximo (bits 7-4 = 0xF) y divisor 1 (bits 3-0 = 0). La pantalla barre
	            //sus 64 filas de a una: f_cuadro = Fosc / (D x K x 64), con K = 1 + 15 + 50 = 66 por la
	            //precarga 0xF1. Con 0x80 (~370 kHz) da ~88 Hz y una camara ve la franja del barrido; con
	            //0xF0 el oscilador es el mas rapido y la franja casi no se nota
	0xA8, 0x3F, //Numero de filas: 64 (0x3F = 63, cuenta desde 0)
	0xD3, 0x00, //Sin desplazamiento vertical
	0x40,       //La primera fila de la memoria es la fila de arriba de la pantalla
	0x8D, 0x14, //Enciende la bomba de carga interna (el modulo no trae fuente de 7 V)
	0x20, 0x02, //Modo de direcciones por paginas
	0xA1,       //Columnas al reves: la 127 a la izquierda (asi queda derecha en estos modulos)
	0xC8,       //Filas al reves: barre de abajo hacia arriba (por lo mismo)
	0xDA, 0x12, //Configuracion de los pines COM para 128x64
	0x81, 0xCF, //Contraste
	0xD9, 0xF1, //Periodo de precarga de los pixeles
	0xDB, 0x40, //Nivel de voltaje VCOMH
	0x2E,       //Sin scroll
	0xA4,       //Mostrar lo que hay en la memoria
	0xA6,       //Modo normal (no invertido): bit en 1 = pixel prendido
	0xAF,       //Pantalla encendida
};

/* Configuracion que se reenvia cada 0.5 s (oled_KeepAlive). Es la misma de arriba, pero sin
 * el 0xAE (apagar): asi se corrige cualquier registro que el ruido (o un reinicio de la
 * pantalla al reconectarla) haya cambiado, sin que la pantalla parpadee */
static const uint8_t oled_keep_cmds[] = { //Tabla que se reenvia cada 0.5 s (queda en la flash)
	0xD5, 0xF0, //Reloj interno al maximo (barrido mas rapido: la camara no ve la franja)
	0xA8, 0x3F, //64 filas
	0xD3, 0x00, //Sin desplazamiento vertical
	0x40,       //Primera fila arriba
	0x8D, 0x14, //Bomba de carga encendida
	0x20, 0x02, //Direcciones por paginas
	0xA1,       //Columnas al reves
	0xC8,       //Filas al reves
	0xDA, 0x12, //Pines COM para 128x64
	0x81, 0xCF, //Contraste
	0xD9, 0xF1, //Precarga
	0xDB, 0x40, //VCOMH
	0x2E,       //Sin scroll
	0xA4,       //Mostrar la memoria
	0xA6,       //No invertido
	0xAF,       //Encendida
};

static bool oled_Command(const uint8_t *cmds, uint16_t len); //Prototipo: manda comandos (esta mas abajo). [Puntero: cmds = direccion de la lista de comandos]
static bool oled_SendPage(uint8_t page);                     //Prototipo: manda una pagina del framebuffer

/* oled_Init: revisa que la pantalla conteste en 0x3C, le manda la secuencia de arranque
 * y la deja en negro. main.c le pasa &hi2c1. Devuelve false si la pantalla no responde */
bool oled_Init(I2C_HandleTypeDef *hi2c) //[Puntero: hi2c = direccion de la ficha del bus I2C1]
{
	oled_i2c = hi2c;                                                                       //Guardo la direccion del bus para usarla siempre. [Puntero: copio la direccion]
	oled_present = HAL_I2C_IsDeviceReady(oled_i2c, OLED_ADDR << 1, 2U, OLED_TIMEOUT) == HAL_OK; //Llama a 0x3C (corrida: 0x78) hasta 2 veces; true si contesta ACK. [Puntero: oled_i2c]
	if (!oled_present)                      //No contesto?
	{
		return false; //Sin pantalla el programa sigue, solo no dibuja
	}
	oled_present = oled_Command(oled_init_cmds, (uint16_t)sizeof oled_init_cmds); //Manda toda la tabla de arranque; sizeof = cuantos bytes tiene la tabla. [Puntero: el nombre de un arreglo es la direccion de su primer byte]
	if (!oled_present) //Contesto la direccion pero no recibio la tabla?
	{
		return false; //Se cuenta como que no esta
	}
	oled_Clear();                    //Borra el framebuffer (todo negro)
	oled_present = oled_FlushAll();  //Manda el framebuffer negro a la pantalla; si falla, no esta lista
	return oled_present; //true si todo salio bien
}

/* oled_IsPresent: dice si el ultimo oled_Init encontro la pantalla. La usa main.c en info y oled */
bool oled_IsPresent(void) //true si la pantalla contesto al arrancar
{
	return oled_present; //Lo que quedo guardado en oled_Init
}

/* oled_Clear: borra el framebuffer. La pantalla cambia cuando se manda */
void oled_Clear(void) //Borra el framebuffer (todo negro)
{
	memset(framebuffer, 0, sizeof framebuffer); //Pone los 1024 bytes en 0 (todos los pixeles apagados)
}

/* oled_SetPixel: prende o apaga un pixel en el framebuffer. Si (x, y) queda fuera de la
 * pantalla no hace nada, asi las otras funciones de dibujo no tienen que revisar bordes */
void oled_SetPixel(int16_t x, int16_t y, bool on) //Prende o apaga un pixel del framebuffer
{
	size_t index; //En que byte del framebuffer esta el pixel
	uint8_t mask; //Que bit de ese byte es el pixel

	if ((x < 0) || (y < 0) || (x >= (int16_t)OLED_WIDTH) || (y >= (int16_t)OLED_HEIGHT)) //Fuera de la pantalla?
	{
		return; //Se ignora
	}
	index = ((size_t)(y / 8) * OLED_WIDTH) + (size_t)x; //Byte = pagina (y / 8) x 128 + columna x
	mask = (uint8_t)(1U << (y % 8));                    //Bit = fila dentro de la pagina (y % 8): un 1 corrido a esa posicion
	if (on) //Hay que prenderlo?
	{
		framebuffer[index] |= mask; //OR: pone ese bit en 1 sin tocar los otros
	}
	else //Hay que apagarlo
	{
		framebuffer[index] &= (uint8_t)~mask; //AND con la mascara invertida: pone ese bit en 0 sin tocar los otros
	}
}

/* oled_DrawVLine: linea vertical en la columna x, de y0 a y1 (en cualquier orden) */
void oled_DrawVLine(int16_t x, int16_t y0, int16_t y1) //Raya vertical de y0 a y1 en la columna x
{
	int16_t y;     //Fila actual
	int16_t y_aux; //Auxiliar para intercambiar

	if (y0 > y1) //Vienen al reves?
	{
		y_aux = y0; //Los intercambio para ir siempre de arriba hacia abajo
		y0 = y1; //y0 pasa a ser el de arriba
		y1 = y_aux; //y1 queda con el valor que tenia y0
	}
	for (y = y0; y <= y1; y++) //Recorre las filas
	{
		oled_SetPixel(x, y, true); //Prende cada pixel
	}
}

/* oled_DrawHLine: linea horizontal en la fila y, de x0 a x1.
 * dotted = 1 continua, 2 un pixel si y otro no, 3 uno de cada tres... */
void oled_DrawHLine(int16_t x0, int16_t x1, int16_t y, uint8_t dotted) //Raya horizontal de x0 a x1 en la fila y (punteada si dotted no es 0)
{
	int16_t x; //Columna actual

	if (dotted == 0U) //0 no tiene sentido
	{
		dotted = 1U; //Se toma como continua
	}
	for (x = x0; x <= x1; x += (int16_t)dotted) //Recorre las columnas saltando de a dotted
	{
		oled_SetPixel(x, y, true); //Prende el pixel
	}
}

/* oled_SetTextColor: true = letras prendidas (normal); false = letras apagadas, para escribir
 * sobre un rectangulo relleno (el boton seleccionado del menu). Queda asi hasta cambiarlo */
void oled_SetTextColor(bool on) //Elige si las letras se dibujan prendidas o apagadas
{
	text_on = on; //Lo usan oled_DrawChar y oled_DrawString
}

/* oled_DrawRect: solo el borde de un rectangulo con su esquina de arriba a la izquierda en (x, y) */
void oled_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h) //Contorno de un rectangulo
{
	if ((w <= 0) || (h <= 0)) //Un rectangulo sin tamano?
	{
		return; //No hay nada que dibujar
	}
	oled_DrawHLine(x, (int16_t)(x + w - 1), y, 1U);               //Borde de arriba
	oled_DrawHLine(x, (int16_t)(x + w - 1), (int16_t)(y + h - 1), 1U); //Borde de abajo
	oled_DrawVLine(x, y, (int16_t)(y + h - 1));                   //Borde izquierdo
	oled_DrawVLine((int16_t)(x + w - 1), y, (int16_t)(y + h - 1)); //Borde derecho
}

/* oled_FillRect: rectangulo relleno. Con on = false sirve para borrar un pedazo */
void oled_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on) //Rectangulo lleno (prendido o apagado)
{
	int16_t i; //Columna actual
	int16_t j; //Fila actual

	for (i = 0; i < w; i++) //Recorre las columnas
	{
		for (j = 0; j < h; j++) //Recorre las filas
		{
			oled_SetPixel((int16_t)(x + i), (int16_t)(y + j), on); //Prende (o apaga) cada pixel
		}
	}
}

/* oled_DrawCircle: circulo de radio r con centro en (xc, yc).
 * Recorre el cuadrado que lo encierra y prende los pixeles cuya distancia al centro cumple
 * x^2 + y^2 <= r^2 (relleno) o queda en el anillo del borde (solo el borde) */
void oled_DrawCircle(int16_t xc, int16_t yc, int16_t r, bool fill) //Circulo de radio r (lleno si fill)
{
	int16_t dx;  //Distancia horizontal al centro
	int16_t dy;  //Distancia vertical al centro
	int32_t d2;  //dx^2 + dy^2
	int32_t out; //Radio al cuadrado (borde de afuera)
	int32_t in;  //(r - 1)^2 (borde de adentro del anillo)

	out = (int32_t)r * r + r;             //El + r redondea el borde para que no quede cuadrado
	in = (int32_t)(r - 1) * (r - 1) + (r - 1); //Lo mismo para el radio de adentro
	for (dy = (int16_t)(-r); dy <= r; dy++) //Filas del cuadrado
	{
		for (dx = (int16_t)(-r); dx <= r; dx++) //Columnas del cuadrado
		{
			d2 = (int32_t)dx * dx + (int32_t)dy * dy; //Distancia al cuadrado (sin raiz: no hace falta)
			if ((d2 <= out) && (fill || (d2 > in))) //Dentro del circulo y, si es solo borde, fuera del circulo de adentro
			{
				oled_SetPixel((int16_t)(xc + dx), (int16_t)(yc + dy), true); //Prende el pixel
			}
		}
	}
}

/* oled_DrawChar: dibuja una letra con su esquina de arriba a la izquierda en (x, y).
 * Con scale cada pixel de la letra se vuelve un cuadrado de scale x scale (letra mas grande) */
void oled_DrawChar(int16_t x, int16_t y, char c, uint8_t scale) //Dibuja una letra de 5 x 7 (scale la agranda)
{
	uint8_t col;   //Columna de la letra (0 a 4)
	uint8_t row;   //Fila de la letra (0 a 7)
	uint8_t bits;  //Los 8 pixeles de una columna de la letra
	uint8_t dx;    //Repeticion a lo ancho por la escala
	uint8_t dy;    //Repeticion a lo alto por la escala

	if (((uint8_t)c < FONT_FIRST) || ((uint8_t)c > FONT_LAST)) //La letra no esta en la tabla?
	{
		c = '?'; //Dibujo un signo de pregunta
	}
	if (scale == 0U) //0 no tiene sentido
	{
		scale = 1U; //Se toma tamano normal
	}
	for (col = 0U; col < FONT_WIDTH; col++) //Recorre las 5 columnas de la letra
	{
		bits = font5x7[(uint8_t)c - FONT_FIRST][col]; //Busca la letra en la tabla (fila = codigo ASCII - el primero) y toma esta columna
		for (row = 0U; row < 8U; row++)               //Recorre las 8 filas de la columna
		{
			if ((bits & (1U << row)) != 0U) //Este pixel de la letra va prendido?
			{
				for (dx = 0U; dx < scale; dx++) //Lo repite scale veces a lo ancho
				{
					for (dy = 0U; dy < scale; dy++) //Y scale veces a lo alto
					{
						oled_SetPixel((int16_t)(x + (col * scale) + dx), (int16_t)(y + (row * scale) + dy), text_on); //Prende (o apaga, si el texto va invertido) el pixel en su posicion final
					}
				}
			}
		}
	}
}

/* oled_DrawString: dibuja un texto letra por letra. Cada letra ocupa 6 x scale columnas
 * (5 de la letra + 1 de espacio) */
void oled_DrawString(int16_t x, int16_t y, const char *text, uint8_t scale) //[Puntero: text = direccion de la primera letra del texto]
{
	uint8_t i; //Posicion dentro del texto

	for (i = 0U; (text[i] != '\0') && (i < 32U); i++) //Hasta el fin del texto ('\0') o 32 letras, nunca cabrian mas. [Puntero: text[i] = la letra que esta i posiciones despues de text]
	{
		oled_DrawChar((int16_t)(x + (i * 6 * scale)), y, text[i], scale); //Dibuja la letra i corrida 6 x scale columnas por cada letra anterior
	}
}

/* oled_FlushStep: manda la siguiente pagina del framebuffer (una sola, unos 12 ms a 100 kHz).
 * La llama la maquina de estados en STATE_FLUSH. Revisa si la pagina salio:
 *   OLED_STEP_MORE  = salio bien y faltan paginas
 *   OLED_STEP_DONE  = salio la ultima (la 7): cuadro completo
 *   OLED_STEP_ERROR = fallo: main.c deja de dibujar y recupera la pantalla */
oled_step_t oled_FlushStep(void) //Manda una pagina y dice como le fue
{
	if (!oled_present) //No hay pantalla?
	{
		return OLED_STEP_ERROR; //No se puede mandar nada: que main.c intente recuperarla
	}
	if (!oled_SendPage(flush_page)) //Manda una pagina; si el I2C no la entrego...
	{
		oled_errors++;    //...se cuenta el error
		flush_page = 0U;  //El cuadro se descarta: el siguiente empieza desde arriba
		return OLED_STEP_ERROR; //Aviso a main.c
	}
	flush_page++;                 //Paso a la siguiente
	if (flush_page >= OLED_PAGES) //Ya fueron las 8?
	{
		flush_page = 0U;       //La proxima vez empiezo desde arriba
		return OLED_STEP_DONE; //Cuadro completo
	}
	return OLED_STEP_MORE; //Todavia faltan paginas
}

/* oled_FlushReset: el siguiente oled_FlushStep empieza en la pagina 0 (para un cuadro nuevo) */
void oled_FlushReset(void) //El siguiente envio empieza en la pagina 0
{
	flush_page = 0U; //Desde arriba
}

/* oled_FlushAll: manda las 8 paginas de una vez. Solo se usa al arrancar y al recuperar */
bool oled_FlushAll(void) //Manda las 8 paginas seguidas (solo al arrancar)
{
	uint8_t page; //Pagina actual

	flush_page = 0U; //El siguiente oled_FlushStep empieza desde arriba
	for (page = 0U; page < OLED_PAGES; page++) //Recorre las 8 paginas
	{
		if (!oled_SendPage(page)) //La manda; si falla...
		{
			oled_errors++; //...se cuenta
			return false;  //Y no sigo
		}
	}
	return true; //Las 8 salieron
}

/* oled_KeepAlive: reenvia la configuracion (oled_keep_cmds). main.c la llama cada 0.5 s */
bool oled_KeepAlive(void) //Reenvia la configuracion sin apagar la pantalla
{
	if (!oled_present) //No hay pantalla?
	{
		return false; //Nada que hacer
	}
	if (!oled_Command(oled_keep_cmds, (uint16_t)sizeof oled_keep_cmds)) //Manda la tabla; si falla...
	{
		oled_errors++; //...se cuenta
		return false;  //Y se avisa
	}
	return true; //Configuracion al dia
}

/* oled_GetErrors: cuantos mensajes I2C han fallado (para el comando oled) */
uint32_t oled_GetErrors(void) //Cuantos mensajes I2C han fallado
{
	return oled_errors; //El contador
}

/* oled_Command: manda una lista de comandos con el byte de control 0x00 adelante */
static bool oled_Command(const uint8_t *cmds, uint16_t len) //[Puntero: cmds = direccion del primer comando de la lista]
{
	return HAL_I2C_Mem_Write(oled_i2c, OLED_ADDR << 1, OLED_CTRL_CMD, I2C_MEMADD_SIZE_8BIT, //Escribe por I2C: bus, 0x3C corrida, byte de control 0x00... [Puntero: oled_i2c]
	                         (uint8_t *)cmds, len, OLED_TIMEOUT) == HAL_OK; //...y luego los comandos; true si contesto. [Puntero: cmds, sin el const porque la HAL lo pide asi]
}

/* oled_SendPage: ubica el cursor de la pantalla al inicio de la pagina y manda sus 128 bytes */
static bool oled_SendPage(uint8_t page) //Manda una pagina (128 bytes) por I2C
{
	uint8_t cmds[3]; //Los 3 comandos para ubicarse

	cmds[0] = (uint8_t)(0xB0U + page); //0xB0 a 0xB7: escoge la pagina
	cmds[1] = 0x00U;                   //Mitad baja del numero de columna = 0
	cmds[2] = 0x10U;                   //Mitad alta del numero de columna = 0 (o sea, columna 0)
	if (!oled_Command(cmds, 3U))       //Manda los 3 comandos; si no contesta...
	{
		return false; //...no sigo
	}
	return HAL_I2C_Mem_Write(oled_i2c, OLED_ADDR << 1, OLED_CTRL_DATA, I2C_MEMADD_SIZE_8BIT, //Escribe por I2C con el byte de control 0x40 (pixeles)... [Puntero: oled_i2c]
	                         &framebuffer[page * OLED_WIDTH], OLED_WIDTH, OLED_TIMEOUT) == HAL_OK; //...los 128 bytes de esta pagina. [Puntero: &framebuffer[...] = direccion del primer byte de la pagina]
}
