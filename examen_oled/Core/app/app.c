/*
 ******************************************************************************
 * PRACTICA DEL EXAMEN DE TALLER - OLED, Tiny RTC, MPU6050, tira WS2812B y ADC
 * Valentina Lopera Urrego (Taller V, 2026-S2)
 *
 * DESCRIPCION DEL SISTEMA
 * La pantalla OLED tiene dos modos que se cambian desde la terminal (CoolTerm
 * o el script tools/plot_serial.py):
 *   - Modo hora (mode clock): hora, dia de la semana y fecha del Tiny RTC.
 *   - Modo acelerometro (mode accel): grafica que se desplaza con los ejes
 *     del MPU6050 (los tres o uno solo, comando axis).
 * La senal del ADC (PA0) y el acelerometro se mandan al PC con "stream on"
 * para graficarlos con tools/plot_serial.py. La tira WS2812B se maneja con
 * el MOSI de SPI1: en modo hora marca los segundos y en modo acelerometro es
 * un nivel de burbuja. Su brillo sale del potenciometro (leds auto).
 *
 * HARDWARE UTILIZADO (Nucleo STM32F411RE, HSI 16 MHz)
 *   LD2 heartbeat .......... PA5 (TIM2, 250 ms)
 *   USART2 ST-LINK ......... PA2 TX / PA3 RX, 115200 8N1, DMA1 S5/S6
 *   I2C1 a 100 kHz ......... PB8 SCL (D15) / PB9 SDA (D14)
 *       OLED SSD1306 ....... 0x3C, 3.3 V
 *       Tiny RTC DS1307 .... 0x68, 5 V (el EEPROM del modulo esta en 0x50)
 *       MPU6050 (GY-521) ... 0x69, 3.3 V o 5 V, AD0 a 3.3 V (!)
 *   SPI1 MOSI .............. PA7 (D11) -> DIN de la tira, SPI a 4 MHz, DMA2 S3
 *   ADC1 canal 0 ........... PA0 (A0), potenciometro entre 3.3 V y GND
 *
 * FUNCIONAMIENTO
 * app_Loop() nunca se queda esperando: cada tarea revisa HAL_GetTick() y se
 * hace solo cuando le toca.
 *   - Cada 20 ms: lee el ADC y el MPU6050, guarda la muestra en la grafica
 *     y, si el stream esta prendido, manda "$,ms,adc,ax,ay,az".
 *   - Cada 250 ms (modo hora): lee el RTC.
 *   - Cada 40 ms: actualiza la tira por DMA.
 *   - Pantalla: dibuja un cuadro completo en el framebuffer y despues manda
 *     una pagina por pasada (8 paginas = un cuadro, unos 100 ms).
 *   - La terminal funciona igual que en la tarea 3: eco, linea, parser y
 *     comando.
 ******************************************************************************
 */

#include <stdbool.h>       //para poder usar bool, true y false
#include <stdio.h>         //para armar textos, snprintf escribe un texto dentro de una variable
#include <stdlib.h>        //para abs() y labs()
#include <string.h>        //para strlen
#include "stm32f4xx_hal.h" //la libreria HAL de ST (HAL_GetTick)
#include "app.h"           //las funciones que llama el main y las que usan los comandos
#include "uart2.h"         //la terminal por USART2
#include "cmd_parser.h"    //para partir la linea en palabras (cmdParser_Parse)
#include "commands.h"      //para ejecutar el comando escrito (commands_Execute)
#include "i2c1.h"          //el bus I2C compartido
#include "oled.h"          //la pantalla
#include "ds1307.h"        //el Tiny RTC
#include "mpu6050.h"       //el acelerometro
#include "adc1.h"          //la senal analoga
#include "ws2812.h"        //la tira de LEDs

#define SAMPLE_PERIOD_MS 20U   //ADC + acelerometro + stream: 50 muestras por segundo
#define RTC_PERIOD_MS    250U  //lectura del RTC en modo hora
#define LED_PERIOD_MS    40U   //refresco de la tira: 25 veces por segundo
#define FRAME_PERIOD_MS  100U  //como maximo 10 cuadros por segundo en la OLED
#define LINE_MAX_LEN     63U   //la linea de comando mas larga, sin el '\0'
#define GRAPH_TOP        11    //primera fila de la grafica (arriba van los numeros)
#define GRAPH_BOTTOM     63    //ultima fila de la grafica
#define GRAPH_CENTER     ((GRAPH_TOP + GRAPH_BOTTOM) / 2) //fila del 0 g
#define GRAPH_HALF       ((GRAPH_BOTTOM - GRAPH_TOP) / 2) //pixeles de 0 a 2 g
#define GRAPH_RANGE_MG   2000  //la grafica va de -2 g a +2 g
#define LED_MAX_LEVEL    128U  //brillo maximo de la tira (de 255), cuida la fuente de 5 V
#define LEVEL_OK_MG      150   //inclinacion que todavia cuenta como "a nivel"

static app_mode_t mode = APP_MODE_CLOCK;  //modo de la pantalla
static bool stream_on = false;            //true: se mandan muestras al PC
static app_axis_t graph_axis = APP_AXIS_ALL; //eje que se grafica
static int16_t led_level = APP_LEDS_AUTO; //brillo de la tira, en % o automatico
static uint16_t last_adc = 0U;            //ultima muestra del ADC
static accel_t last_accel = {0, 0, 0};    //ultima muestra del acelerometro
static bool accel_valid = false;          //true si la ultima lectura del MPU salio bien
static rtc_time_t rtc_now;                //ultima hora leida
static bool rtc_valid = false;            //true si la ultima lectura del RTC salio bien

static int16_t graph[3][OLED_WIDTH]; //ultimas 128 muestras de cada eje, en mg
static uint8_t graph_head = 0U;      //donde va la siguiente muestra
static uint8_t graph_count = 0U;     //cuantas muestras hay (maximo 128)

static char line[LINE_MAX_LEN + 1U]; //la linea que se esta escribiendo, +1 para el '\0'
static uint16_t line_len = 0U;       //cuantos caracteres lleva la linea
static bool line_too_long = false;   //true si la linea se paso

static void app_Banner(void);                    //Prototipo: mensaje de arranque
static void app_Sample(uint32_t now);            //Prototipo: ADC, MPU, grafica y stream
static void app_UpdateLeds(void);                //Prototipo: colores de la tira
static void app_UpdateDisplay(uint32_t now);     //Prototipo: dibuja y manda la OLED de a una pagina
static void app_DrawClock(void);                 //Prototipo: pantalla del modo hora
static void app_DrawAccel(void);                 //Prototipo: pantalla del modo acelerometro
static void app_DrawTrace(uint8_t axis);         //Prototipo: una linea de la grafica
static void app_FormatG(char *out, size_t size, int16_t mg); //Prototipo: mg a texto "+0.98"
static void line_AddByte(uint8_t new_byte);      //Prototipo: agrega un byte a la linea
static void line_Execute(void);                  //Prototipo: ejecuta la linea terminada

/* Arranca cada modulo. Los dispositivos I2C que no contesten no detienen el
 * programa: se avisa en la terminal y en la pantalla */
void app_Init(void)
{
	uart2_Init();             //Primero la terminal, para poder avisar
	i2c1_Init();              //Bus I2C (libera el bus y configura I2C1)
	(void)oled_Init();        //Pantalla
	(void)ds1307_Init();      //Tiny RTC
	(void)mpu6050_Init();     //Acelerometro
	adc1_Init();              //Potenciometro
	ws2812_Init();            //Tira de LEDs, arranca apagada
	app_Banner();             //Mensaje de arranque con lo que se encontro
}

/* Una pasada: terminal, tareas con periodo, pantalla y envio */
void app_Loop(void)
{
	static uint32_t t_sample = 0U; //ultima vez que se muestreo
	static uint32_t t_rtc = 0U;    //ultima lectura del RTC
	static uint32_t t_led = 0U;    //ultimo refresco de la tira
	uint8_t rx[UART2_RX_BLOCK_SIZE]; //bloque recibido por la terminal
	uint16_t n;                    //cuantos bytes llegaron
	uint16_t i;                    //contador del recorrido
	uint32_t now;                  //tiempo actual en ms

	n = uart2_Read(rx);       //Hay un bloque nuevo de la terminal?
	for (i = 0U; i < n; i++)  //Cada byte pasa por el armador de lineas
	{
		line_AddByte(rx[i]); //Eco, y si es Enter ejecuta el comando
	}

	now = HAL_GetTick(); //ms desde el arranque
	if ((now - t_sample) >= SAMPLE_PERIOD_MS) //Toca muestrear?
	{
		t_sample = now;  //Se guarda cuando fue
		app_Sample(now); //ADC, acelerometro, grafica y stream
	}
	if ((mode == APP_MODE_CLOCK) && ((now - t_rtc) >= RTC_PERIOD_MS)) //Toca leer el RTC?
	{
		t_rtc = now;                       //Se guarda cuando fue
		rtc_valid = ds1307_Read(&rtc_now); //Hora y fecha
	}
	if ((now - t_led) >= LED_PERIOD_MS) //Toca refrescar la tira?
	{
		t_led = now;      //Se guarda cuando fue
		app_UpdateLeds(); //Colores segun el modo
	}
	app_UpdateDisplay(now); //Dibuja o manda una pagina
	uart2_Flush();          //Empieza a enviar lo que espera
}

//Cambia el modo y deja la grafica limpia para que no aparezcan datos viejos
void app_SetMode(app_mode_t new_mode)
{
	mode = new_mode;  //Nuevo modo
	graph_count = 0U; //Grafica vacia
}

//Modo actual
app_mode_t app_GetMode(void)
{
	return mode; //El modo
}

//Prende o apaga el stream de muestras
void app_SetStream(bool on)
{
	stream_on = on; //Nuevo estado
}

//true si se estan mandando muestras
bool app_GetStream(void)
{
	return stream_on; //El estado
}

//Cambia el eje de la grafica
void app_SetAxis(app_axis_t axis)
{
	graph_axis = axis; //Nuevo eje
}

//Eje actual
app_axis_t app_GetAxis(void)
{
	return graph_axis; //El eje
}

//Brillo de la tira: 0 a 100 % o APP_LEDS_AUTO
void app_SetLedLevel(int16_t level)
{
	led_level = level; //Nuevo nivel
}

//Nivel actual de la tira
int16_t app_GetLedLevel(void)
{
	return led_level; //El nivel
}

//Ultima muestra del ADC
uint16_t app_GetLastAdc(void)
{
	return last_adc; //0 a 4095
}

//Mensaje de arranque: que dispositivo contesto y como usar la terminal
static void app_Banner(void)
{
	char msg[96]; //texto armado

	uart2_SendText("\r\n=== Examen Taller V: OLED + Tiny RTC + MPU6050 + WS2812B + ADC ===\r\n"); //Titulo
	(void)snprintf(msg, sizeof msg, "oled 0x3C %s | rtc 0x68 %s | mpu 0x69 %s\r\n", //Estado del bus I2C
	               oled_IsPresent() ? "ok" : "NOT FOUND",
	               ds1307_IsPresent() ? "ok" : "NOT FOUND",
	               mpu6050_IsPresent() ? "ok" : "NOT FOUND (AD0 to 3.3V?)");
	uart2_SendText(msg);                                        //Lo envia
	uart2_SendText("type help, mode clock, mode accel\r\n> "); //Ayuda rapida y prompt
}

/* Lee el ADC y el acelerometro, guarda la muestra en la grafica y la manda
 * al PC si el stream esta prendido */
static void app_Sample(uint32_t now)
{
	char msg[48]; //linea del stream

	last_adc = adc1_Read();                      //Una conversion del ADC
	accel_valid = mpu6050_ReadAccel(&last_accel); //Los tres ejes en mg
	if (accel_valid && (mode == APP_MODE_ACCEL))  //Solo se llena la grafica en su modo
	{
		graph[0][graph_head] = last_accel.x;                  //Eje X
		graph[1][graph_head] = last_accel.y;                  //Eje Y
		graph[2][graph_head] = last_accel.z;                  //Eje Z
		graph_head = (uint8_t)((graph_head + 1U) % OLED_WIDTH); //Siguiente posicion (buffer circular)
		if (graph_count < OLED_WIDTH)                         //Todavia no esta lleno?
		{
			graph_count++; //Una muestra mas
		}
	}
	if (stream_on && (uart2_TxFree() > sizeof msg)) //Stream prendido y hay espacio para la linea?
	{
		(void)snprintf(msg, sizeof msg, "$,%lu,%u,%d,%d,%d\r\n", (unsigned long)now, last_adc, //Formato CSV que lee el script
		               last_accel.x, last_accel.y, last_accel.z);
		uart2_SendText(msg); //Se agrega al texto por enviar
	}
}

/* Modo hora: los LEDs se van llenando con los segundos (azul) y el ultimo
 * marca el segundo actual (blanco). Modo acelerometro: un punto que se mueve
 * con la inclinacion en X, verde si esta a nivel y naranja si no */
static void app_UpdateLeds(void)
{
	uint16_t i;        //LED actual
	uint16_t pos;      //LED que se prende
	int32_t tilt;      //inclinacion en X, limitada a +-1000 mg
	uint32_t level;    //brillo de 0 a 255

	level = (led_level == APP_LEDS_AUTO) ? (((uint32_t)last_adc * LED_MAX_LEVEL) / ADC1_FULL_SCALE)
	                                     : (((uint32_t)led_level * LED_MAX_LEVEL) / 100U); //Potenciometro o fijo
	ws2812_SetBrightness((uint8_t)level); //Brillo global
	ws2812_Clear();                       //Arranca todo apagado

	if (mode == APP_MODE_CLOCK) //Modo hora
	{
		pos = rtc_valid ? (uint16_t)((rtc_now.seconds * WS2812_LED_COUNT) / 60U) : 0U; //LED del segundo actual
		for (i = 0U; i < pos; i++) //Los anteriores en azul
		{
			ws2812_SetPixel(i, 0U, 40U, 255U); //Azul
		}
		ws2812_SetPixel(pos, rtc_valid ? 255U : 255U, rtc_valid ? 255U : 0U, rtc_valid ? 255U : 0U); //Blanco, o rojo sin RTC
	}
	else if (accel_valid) //Modo acelerometro con datos
	{
		tilt = last_accel.x; //Inclinacion en X
		if (tilt > 1000)     //Mas de 1 g?
		{
			tilt = 1000; //Se limita
		}
		if (tilt < -1000) //Menos de -1 g?
		{
			tilt = -1000; //Se limita
		}
		pos = (uint16_t)(((tilt + 1000) * (int32_t)(WS2812_LED_COUNT - 1U) + 1000) / 2000); //-1 g -> LED 0, +1 g -> ultimo
		if (abs((int)last_accel.x) < LEVEL_OK_MG) //A nivel?
		{
			ws2812_SetPixel(pos, 0U, 255U, 0U); //Verde
		}
		else //Inclinado
		{
			ws2812_SetPixel(pos, 255U, 80U, 0U); //Naranja
		}
	}
	else //Modo acelerometro sin MPU
	{
		ws2812_SetPixel(0U, 255U, 0U, 0U); //Un LED rojo: falta el MPU
	}
	(void)ws2812_Show(); //Si el envio anterior no termino, se manda en el siguiente refresco
}

/* Maquina de dos estados: DRAW (dibuja un cuadro completo en el
 * framebuffer) y SEND (manda una pagina por pasada hasta completar 8) */
static void app_UpdateDisplay(uint32_t now)
{
	static bool sending = false;  //true mientras se mandan las paginas del cuadro
	static uint32_t t_frame = 0U; //cuando se dibujo el ultimo cuadro

	if (!oled_IsPresent()) //Sin pantalla?
	{
		return; //Nada que hacer
	}
	if (sending) //Estado SEND
	{
		sending = !oled_FlushStep(); //Una pagina; cuando llega a la 8 vuelve a DRAW
	}
	else if ((now - t_frame) >= FRAME_PERIOD_MS) //Estado DRAW y ya toca un cuadro nuevo
	{
		t_frame = now; //Se guarda cuando fue
		oled_Clear();  //Framebuffer en negro
		if (mode == APP_MODE_CLOCK) //Que se dibuja?
		{
			app_DrawClock(); //Hora y fecha
		}
		else //Modo acelerometro
		{
			app_DrawAccel(); //Grafica
		}
		sending = true; //Ahora a mandarlo
	}
}

/* Modo hora:
 *   MODO HORA          RTC
 *   ----------------------
 *      14:35:07            (escala 2)
 *       Viernes
 *      27/11/26            (escala 2) */
static void app_DrawClock(void)
{
	static const char *const days[8] = {"?", "Lunes", "Martes", "Miercoles", "Jueves", "Viernes", "Sabado", "Domingo"};
	char text[16];   //texto armado
	uint8_t wd;      //dia de la semana 1 a 7
	int16_t x;       //columna para centrar

	oled_DrawString(0, 0, "MODO HORA", 1U); //Titulo
	oled_DrawHLine(0, 127, 9, 2U);          //Linea punteada debajo
	if (!rtc_valid) //El RTC no contesto?
	{
		oled_DrawString(16, 18, "--:--:--", 2U);     //Hora vacia
		oled_DrawString(4, 44, "Tiny RTC no responde", 1U); //Aviso
		oled_DrawString(10, 54, "(0x68, VCC a 5V)", 1U);  //Pista
		return;                                       //Nada mas que dibujar
	}
	(void)snprintf(text, sizeof text, "%02u:%02u:%02u", rtc_now.hours, rtc_now.minutes, rtc_now.seconds); //HH:MM:SS
	oled_DrawString(16, 14, text, 2U); //8 letras x 12 px = 96 px, centrado en 128

	wd = ((rtc_now.weekday >= 1U) && (rtc_now.weekday <= 7U)) ? rtc_now.weekday : 0U; //Dia valido o "?"
	x = (int16_t)((OLED_WIDTH - (6U * (uint32_t)strlen(days[wd]))) / 2U);             //Centra el nombre
	oled_DrawString(x, 35, days[wd], 1U);                                              //Dia de la semana

	(void)snprintf(text, sizeof text, "%02u/%02u/%02u", rtc_now.day, rtc_now.month, rtc_now.year); //DD/MM/AA
	oled_DrawString(16, 47, text, 2U); //Fecha en escala 2
}

/* Modo acelerometro: arriba los valores en g y abajo la grafica que se
 * desplaza, con una linea punteada en 0 g y marcas en +-1 g */
static void app_DrawAccel(void)
{
	char text[32];  //texto armado
	char gx[8];     //X en g
	char gy[8];     //Y en g
	char gz[8];     //Z en g
	uint8_t axis;   //eje actual

	if (!accel_valid) //El MPU no contesto?
	{
		oled_DrawString(0, 0, "MODO ACELEROMETRO", 1U); //Titulo
		oled_DrawString(4, 24, "MPU6050 no responde", 1U); //Aviso
		oled_DrawString(4, 36, "AD0 a 3.3V -> 0x69", 1U);  //Pista
		return;                                           //Nada mas que dibujar
	}
	app_FormatG(gx, sizeof gx, last_accel.x); //Los tres ejes a texto
	app_FormatG(gy, sizeof gy, last_accel.y);
	app_FormatG(gz, sizeof gz, last_accel.z);
	if (graph_axis == APP_AXIS_ALL) //Los tres ejes?
	{
		(void)snprintf(text, sizeof text, "X%s Y%s Z%s", gx, gy, gz); //20 letras = 120 px
	}
	else //Un solo eje
	{
		(void)snprintf(text, sizeof text, "EJE %c  %s g", (char)('X' + (char)graph_axis), //Nombre del eje
		               (graph_axis == APP_AXIS_X) ? gx : ((graph_axis == APP_AXIS_Y) ? gy : gz)); //Su valor
	}
	oled_DrawString(0, 0, text, 1U); //Fila de arriba

	oled_DrawHLine(0, 127, GRAPH_CENTER, 4U);                                  //0 g punteado
	oled_DrawHLine(0, 3, GRAPH_CENTER - (GRAPH_HALF / 2), 1U);                 //Marca de +1 g
	oled_DrawHLine(0, 3, GRAPH_CENTER + (GRAPH_HALF / 2), 1U);                 //Marca de -1 g
	for (axis = 0U; axis < 3U; axis++) //Recorre los ejes
	{
		if ((graph_axis == APP_AXIS_ALL) || ((uint8_t)graph_axis == axis)) //Este eje se dibuja?
		{
			app_DrawTrace(axis); //Su linea
		}
	}
}

/* Dibuja la linea de un eje: la muestra mas vieja a la izquierda y la mas
 * nueva a la derecha. Cada punto se une con el anterior con una linea
 * vertical, asi los cambios rapidos no dejan huecos. Al final pone la letra
 * del eje junto al ultimo punto */
static void app_DrawTrace(uint8_t axis)
{
	uint8_t x;          //columna de la pantalla
	uint8_t index;      //posicion en el buffer circular
	int16_t y;          //fila del punto actual
	int16_t y_prev = 0; //fila del punto anterior
	int32_t mg;         //valor de la muestra

	for (x = 0U; x < graph_count; x++) //Recorre las muestras guardadas
	{
		index = (uint8_t)((graph_head + OLED_WIDTH - graph_count + x) % OLED_WIDTH); //De la mas vieja a la mas nueva
		mg = graph[axis][index];                                                    //Valor en mg
		y = (int16_t)(GRAPH_CENTER - ((mg * GRAPH_HALF) / GRAPH_RANGE_MG));         //mg a fila (arriba es positivo)
		if (y < GRAPH_TOP)    //Se sale por arriba?
		{
			y = GRAPH_TOP; //Se recorta
		}
		if (y > GRAPH_BOTTOM) //Se sale por abajo?
		{
			y = GRAPH_BOTTOM; //Se recorta
		}
		oled_DrawVLine((int16_t)(OLED_WIDTH - graph_count + x), (x == 0U) ? y : y_prev, y); //Une con el punto anterior
		y_prev = y; //Para el siguiente
	}
	if ((graph_count > 0U) && (graph_axis == APP_AXIS_ALL)) //Con los tres ejes, se marca cual es cual
	{
		y = (int16_t)(y_prev - 9);  //Letra encima del ultimo punto
		if (y < GRAPH_TOP)          //No cabe encima?
		{
			y = (int16_t)(y_prev + 2); //Va debajo
		}
		oled_DrawChar(114 - (int16_t)(axis * 7U), y, (char)('X' + (char)axis), 1U); //X, Y o Z separadas
	}
}

//Pasa mg a texto con signo y dos decimales: 980 -> "+0.98", -1500 -> "-1.50"
static void app_FormatG(char *out, size_t size, int16_t mg)
{
	int32_t value = mg; //copia con mas bits, para que -32768 no se desborde

	(void)snprintf(out, size, "%c%ld.%02ld", (value < 0) ? '-' : '+', //Signo
	               (long)(labs(value) / 1000L), (long)((labs(value) % 1000L) / 10L)); //Entero y dos decimales
}

/* Agrega un byte a la linea y le hace eco. Enter (\r, \n o \r\n) termina la
 * linea y llama a line_Execute() (igual que en la tarea 3) */
static void line_AddByte(uint8_t new_byte)
{
	static uint8_t previous_byte = 0U; //el byte anterior, sirve para detectar el \r\n

	if ((new_byte == '\n') && (previous_byte == '\r')) //Es el \n de un \r\n?
	{
		previous_byte = new_byte; //Recuerda este byte
		return;                   //Segunda parte del \r\n, ya se atendio
	}
	previous_byte = new_byte; //Recuerda este byte

	if ((new_byte == '\r') || (new_byte == '\n')) //Fin de linea
	{
		uart2_SendText("\r\n"); //Baja a la linea siguiente
		line_Execute();         //Ejecuta la linea
		uart2_SendText("> ");   //Muestra el prompt
	}
	else if ((new_byte == 0x08U) || (new_byte == 0x7FU)) //Backspace o Delete?
	{
		if (line_len > 0U) //Hay algo que borrar?
		{
			line_len--;                 //Una letra menos
			uart2_SendText("\b \b");    //Borra la letra en la terminal
		}
	}
	else if (line_len < LINE_MAX_LEN) //Todavia cabe en la linea?
	{
		line[line_len] = (char)new_byte; //Guarda el caracter
		line_len++;                      //Una letra mas
		uart2_SendBytes(&new_byte, 1U);  //Eco
	}
	else //Si no
	{
		line_too_long = true; //Sigue leyendo pero rechaza la linea
	}
}

/* Convierte la linea en string C, la analiza, ejecuta el comando y la vacia */
static void line_Execute(void)
{
	cmd_t cmd;       //comando ya analizado
	char reply[160]; //respuesta del comando (help es la mas larga)

	if (line_too_long) //La linea se paso?
	{
		uart2_SendText("error: line too long\r\n"); //Avisa
	}
	else //Si no
	{
		line[line_len] = '\0';           //Ahora si es un string C
		if (cmdParser_Parse(line, &cmd)) //false para una linea vacia
		{
			commands_Execute(&cmd, reply, sizeof reply); //Ejecuta el comando y llena reply
			uart2_SendText(reply);                       //Envia la respuesta
			uart2_SendText("\r\n");                      //Baja a la linea siguiente
		}
	}
	line_len = 0U;         //La linea queda vacia
	line_too_long = false; //Ya no esta pasada
}
