/**
 ******************************************************************************
 * @file           : main.c
 * @author         : Valentina Lopera Urrego
 * @brief          : Examen de Taller V. Procesador a 100 MHz, MCO1 configurable,
 *                   OLED 0.96" (I2C), MPU6050 (I2C), tira WS2812B de 5 LEDs
 *                   (SPI + DMA) y reloj (Tiny RTC si esta, si no un reloj por software).
 *                   Librerias HAL, organizado como una Maquina de Estados Finitos
 *                   (FSM) igual que el Taller Joystick ADC UART.
 ******************************************************************************
 *
 *** Mapeo de Pines (Nucleo-F411RE):
 ** MCO1 -> PA8 (D7), AF00: saca HSI, LSE o PLL con preescaler /1 a /5 (para el osciloscopio)
 *
 ** I2C1 - AF04, 400 kHz (modo rapido): pantalla y acelerometro
 * - SCL -> PB8 (D15)   SDA -> PB9 (D14)
 * - OLED SSD1306 0.96" 128x64 ...... 0x3C
 * - MPU6050 (GY-521) ............... 0x68 (AD0 en GND) o 0x69 (AD0 a 3.3 V): se detecta solo
 *
 ** I2C2 - 100 kHz (modo estandar): Tiny RTC, en su propio bus porque el DS1307 no va mas rapido
 * - SCL -> PB10 (D6), AF04   SDA -> PB3 (D3), AF09
 * - Tiny RTC DS1307 ................ 0x68 (VCC a 5 V; la pila CR2032 solo es respaldo)
 * - EEPROM AT24C32 del modulo ...... 0x50 (no se usa)
 *
 ** SPI1 - AF05, solo MOSI:
 * - MOSI -> PA7 (D11) -> DI de la tira (DO queda libre, es para encadenar otra tira)
 *
 ** UART USART2 - AF07 (COM virtual del ST-Link): TX -> PA2, RX -> PA3
 *
 ** BLINKY TIM4 -> PH1 (cambia cada 250 ms, siempre). PH1 queda libre porque se usa el HSI, no el HSE
 *
 *
 * ===================== FUNCIONAMIENTO ===================== *
 *
 * - Reloj del sistema: 100 MHz con el PLL alimentado por el HSI (16 MHz):
 *     VCO_in  = HSI / PLLM       = 16 MHz / 8   = 2 MHz   (debe estar entre 1 y 2 MHz)
 *     VCO_out = VCO_in x PLLN    = 2 MHz x 100  = 200 MHz (debe estar entre 100 y 432 MHz)
 *     SYSCLK  = VCO_out / PLLP   = 200 MHz / 2  = 100 MHz
 *   AHB /1 = 100 MHz, APB1 /2 = 50 MHz (su maximo), APB2 /1 = 100 MHz.
 *   Los timers de APB1 (TIM3, TIM4) reciben 2 x 50 = 100 MHz, porque el divisor de APB1 no es 1.
 *   Flash con 3 estados de espera (FLASH_LATENCY_3) y regulador en escala 1, como pide el
 *   manual de referencia para 90 < HCLK <= 100 MHz a 3.3 V.
 *
 * - MCO1 (PA8): por defecto el PLL / 5 = 20 MHz. Con los comandos mco se cambia la fuente
 *   (HSI 16 MHz, LSE 32.768 kHz, PLL 100 MHz) y el preescaler (/1 a /5).
 *
 * - TIM3 interrumpe cada 50 ms: periodo de muestreo (20 muestras por segundo).
 *   Cada muestra: el MPU6050 por I2C, la grafica y la tira.
 *
 * - OLED: cada 2 muestras (100 ms) se dibuja un cuadro en un framebuffer de
 *   1024 bytes y se manda una pagina (128 bytes, ~12 ms a 100 kHz) por cada
 *   pasada de la FSM, asi nunca se bloquea 100 ms seguidos.
 *
 * - USART2 a 115200 8N1. La recepcion es por interrupcion, un byte a la vez;
 *   con Enter la linea pasa a la FSM como EV_CMD_READY.
 *
 * - SPI1 a 6.25 MHz (100 MHz / 16, 160 ns por bit): cada bit del WS2812B son 8 bits
 *   de SPI (un byte, 1.28 us): 0 -> 11100000 (alto 480 ns), 1 -> 11111000 (alto 800 ns).
 *   Se envia por DMA2 stream 3 canal 3.
 *
 *
 * ===================== FSM ===================== *
 *
 *   Estado actual     Evento              Estado siguiente   Accion [ENTER]
 *   ----------------  ------------------  -----------------  -----------------------------------
 *   STATE_IDLE        EV_ECHO             STATE_ECHO         -
 *   STATE_IDLE        EV_CMD_READY        STATE_COMMAND      -
 *   STATE_IDLE        EV_SAMPLE_TICK      STATE_SAMPLE       -
 *   STATE_IDLE        EV_BLINK_TICK       STATE_BLINK        -
 *   STATE_IDLE        EV_OLED_PAGE        STATE_FLUSH        -
 *   STATE_IDLE        EV_FRAME_TICK       STATE_DRAW         -
 *   STATE_ECHO        (incondicional)     STATE_IDLE         echo_Send()
 *   STATE_COMMAND     (incondicional)     STATE_IDLE         command_Execute()
 *   STATE_SAMPLE      (incondicional)     STATE_LEDS         sample_Process()
 *   STATE_LEDS        (incondicional)     STATE_IDLE         leds_Update()
 *   STATE_BLINK       (incondicional)     STATE_IDLE         led_Toggle()
 *   STATE_DRAW        (incondicional)     STATE_IDLE         oled_Draw() (deja 8 paginas pendientes)
 *   STATE_FLUSH       (incondicional)     STATE_IDLE         oled_FlushStep() (una pagina)
 *   STATE_ERROR       (cualquiera)        STATE_IDLE         recuperacion
 *
 * Comandos (CoolTerm 115200 8N1; el eco lo hace la placa, "Local Echo" apagado):
 *   help | info | scan | mco | mco hsi|lse|pll | mco div 1..5 | accel | mode clock|accel|led
 *   time HH:MM:SS | date DD/MM/AA | axis x|y|z|all | zero [off] | stream accel|off
 *   led auto|off|rainbow|red|green|blue|white|R G B | bright 0..100
 ******************************************************************************
 */

//Includes

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "oled.h"
#include "mpu6050.h"
#include "ds1307.h"
#include "ws2812.h"

#define SAMPLE_MS        50U   //Periodo de muestreo del TIM3
#define FRAMES_EVERY     2U    //Un cuadro de la OLED cada 2 muestras (100 ms)
#define LINE_MAX         63U   //Comando mas largo que se acepta
#define GRAPH_TOP        11    //Primera fila de la grafica (arriba van los numeros)
#define GRAPH_BOTTOM     63    //Ultima fila de la grafica
#define GRAPH_CENTER     ((GRAPH_TOP + GRAPH_BOTTOM) / 2) //Fila del 0 g
#define GRAPH_HALF       ((GRAPH_BOTTOM - GRAPH_TOP) / 2) //Pixeles de 0 a 2 g
#define LED_MAX_LEVEL    128U  //Brillo maximo de la tira (de 255)
#define STREAM_ACCEL     1     //stream accel: "ax,ay,az" en mg

//Estados de la FSM (el QUE)
typedef enum {
	STATE_IDLE, //Reposo: espera un evento sin hacer nada mas (no bloquea)
	STATE_ECHO, //Devuelve a la terminal las teclas que llegaron (eco)
	STATE_COMMAND, //Ejecuta la linea que llego por la terminal
	STATE_SAMPLE, //Lee el MPU6050, guarda la muestra y la manda al PC (cada 50 ms)
	STATE_LEDS, //Calcula los colores y manda la tira por DMA
	STATE_BLINK, //Cambia el LED de PH1
	STATE_DRAW, //Dibuja un cuadro completo en el framebuffer
	STATE_FLUSH, //Manda UNA pagina del framebuffer a la OLED
	STATE_ERROR, //Estado invalido: se recupera hacia STATE_IDLE
	NUM_STATES //Centinela: cantidad de estados, sirve para validar el rango
} State_t;

//Eventos de la FSM
typedef enum {
	EV_NONE, //No ha ocurrido nada
	EV_ECHO, //Hay teclas pendientes de devolver a la terminal
	EV_CMD_READY, //Llego una linea completa por la UART
	EV_SAMPLE_TICK, //Vencio el periodo de muestreo (50 ms)
	EV_BLINK_TICK, //Vencio el periodo del blinky (250 ms)
	EV_OLED_PAGE, //Quedan paginas del cuadro por mandar
	EV_FRAME_TICK //Toca dibujar un cuadro nuevo
} Event_t;

//Modos de la pantalla
typedef enum {
	MODE_CLOCK, //Hora (Tiny RTC o reloj por software)
	MODE_ACCEL, //Grafica del acelerometro
	MODE_LED //Estado de la tira: los 5 LEDs, su color, el modo y el brillo
} Mode_t;

//Que hace la tira
typedef enum {
	LED_AUTO, //Depende del modo: segundos en modo hora, burbuja en modo acelerometro
	LED_COLOR, //Un color fijo para los 5 LEDs
	LED_RAINBOW, //Arcoiris que se mueve
	LED_OFF //Apagada
} LedMode_t;

//Handles de la HAL: globales porque los vectores de stm32f4xx_it.c tambien los usan
UART_HandleTypeDef huart2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;
SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_tx;

//Variables de la FSM
State_t current_state = STATE_IDLE; //Estado actual, siempre inicia en reposo
uint8_t state_entry_flag = 1; //Vale 1 al llegar a un estado para que su [ENTER] corra una vez

//Banderas que dejan los callbacks (volatile: cambian fuera del flujo normal)
volatile uint8_t sample_flag = 0; //TIM3
volatile uint8_t blink_flag = 0; //TIM4
volatile uint8_t cmd_ready = 0; //UART, hay una linea en cmd_buf

//Recepcion de la UART
uint8_t rx_byte = 0; //Donde HAL_UART_Receive_IT deja cada byte
char rx_line[LINE_MAX + 1]; //Linea que se esta escribiendo
uint8_t rx_len = 0; //Caracteres de rx_line
char cmd_buf[LINE_MAX + 1]; //Linea completa que procesa STATE_COMMAND
volatile char echo_buf[32]; //Teclas por devolver: el callback escribe en echo_head y la FSM lee en echo_tail
volatile uint8_t echo_head = 0;
volatile uint8_t echo_tail = 0;

//Estado de la aplicacion
Mode_t mode = MODE_CLOCK; //Modo de la pantalla
uint8_t graph_axis = 3; //0 = X, 1 = Y, 2 = Z, 3 = los tres
uint8_t stream_on = 0; //Que se manda al PC en cada muestra: 0 nada o STREAM_ACCEL
uint32_t mco_source = RCC_MCO1SOURCE_PLLCLK; //Fuente actual del MCO1
uint32_t mco_div = RCC_MCODIV_5; //Preescaler actual del MCO1
const uint32_t mco_div_table[5] = {RCC_MCODIV_1, RCC_MCODIV_2, RCC_MCODIV_3, RCC_MCODIV_4, RCC_MCODIV_5}; //Preescaler 1..5
int16_t zero_off[3] = {0, 0, 0}; //Lo que se le resta a X, Y, Z (mg) despues del comando zero
LedMode_t led_mode = LED_AUTO; //Que hace la tira
uint8_t led_rgb[3] = {255, 255, 255}; //Color de LED_COLOR
int16_t bright_pct = 30; //Brillo de la tira en % (comando bright)
accel_t accel = {0, 0, 0}; //Ultima muestra del MPU6050 en mg
uint8_t accel_ok = 0; //1 si la ultima lectura salio bien
uint8_t frame_count = 0; //Muestras desde el ultimo cuadro
uint8_t frame_flag = 0; //Toca dibujar un cuadro
uint8_t pages_left = 0; //Paginas del cuadro que faltan por mandar

//Reloj por software (mientras el Tiny RTC no tenga pila): fecha y hora de referencia + ms que pasaron
rtc_time_t soft_base = {0, 0, 0, 1, 1, 1, 26}; //Se llena con la hora de compilacion al arrancar
uint32_t soft_base_tick = 0; //HAL_GetTick() cuando se puso soft_base

//Grafica: ultimas 128 muestras de cada eje en mg
int16_t graph[3][OLED_WIDTH];
uint8_t graph_head = 0; //Donde va la siguiente muestra
uint8_t graph_count = 0; //Cuantas hay (maximo 128)

const char *day_names[8] = {"?", "Lunes", "Martes", "Miercoles", "Jueves", "Viernes", "Sabado", "Domingo"};

//Cabecera de funciones

//Drivers de la FSM (el COMO)
Event_t get_next_event(void); //Lee y limpia las banderas y las convierte en UN evento
void sample_Process(void); //MPU6050, grafica y envio al PC
void leds_Update(void); //Colores de la tira segun led_mode
void led_Toggle(void); //Cambia el LED de PH1
void oled_Draw(void); //Dibuja el cuadro del modo actual
void command_Execute(char *line); //Interpreta una linea de la terminal
void uart_Print(const char *text); //Envia un texto por la USART2 (bloqueante)
void echo_Push(char c); //Guarda una tecla para el eco (la llama el callback de la UART)
void echo_Send(void); //Envia las teclas pendientes del eco
bool clock_Get(rtc_time_t *t); //Hora del RTC o del reloj por software; true si viene del RTC
void soft_Get(rtc_time_t *t); //Fecha y hora del reloj por software
void soft_Set(const rtc_time_t *t); //Pone en hora el reloj por software
void build_Time(rtc_time_t *t); //Fecha y hora de cuando se compilo main.c (__DATE__ y __TIME__)
uint8_t days_In_Month(uint8_t month, uint8_t year); //28, 29, 30 o 31
uint8_t weekday_Calc(uint8_t day, uint8_t month, uint8_t year); //1 = lunes ... 7 = domingo
void draw_Clock(void); //Pantalla del modo hora
void clock_Init(void); //Arranca el reloj con la hora de compilacion
void draw_Accel(void); //Pantalla del modo acelerometro
void draw_Leds(void); //Pantalla del modo LED
void draw_Trace(uint8_t axis); //Una linea de la grafica
void format_G(char *out, size_t size, int16_t mg); //mg a texto "+0.98"
void wheel_Color(uint8_t pos, uint8_t *r, uint8_t *g, uint8_t *b); //Color del arcoiris

//Inicializacion del hardware
void SystemClock_Config(void);
void init_GPIO(void);
void init_MCO1(void);
void mco_Set(uint32_t source, uint32_t div); //Cambia la fuente y el preescaler del MCO1
void mco_Print(void); //Imprime la configuracion del MCO1 y la frecuencia esperada
void init_USART2(void);
void init_I2C1(void);
void init_I2C2(void);
void init_SPI1(void);
void init_timer3(void);
void init_timer4(void);
void i2c_BusRecovery(GPIO_TypeDef *port, uint16_t scl, uint16_t sda);
void Error_Handler(void);

//Main

int main(void){
	Event_t current_event = EV_NONE; //Evento que se evalua en cada pasada

	HAL_Init(); //SysTick de 1 ms: HAL_GetTick y los timeouts
	SystemClock_Config();
	init_GPIO();
	init_USART2();
	init_MCO1(); //PA8: PLL / 5 = 20 MHz al arrancar
	init_I2C1();
	init_I2C2();
	init_SPI1();

	uart_Print("\r\n=== Examen Taller V: 100 MHz + MCO1 + OLED + MPU6050 + WS2812B + RTC ===\r\n");
	(void)oled_Init(&hi2c1); //Cada driver guarda el handle del bus y revisa si su dispositivo contesta
	(void)mpu6050_Init(&hi2c1);
	(void)ds1307_Init(&hi2c2); //El Tiny RTC esta en su propio bus
	clock_Init(); //Reloj por software con la hora de compilacion; si el RTC no tiene fecha valida, tambien se la pone
	ws2812_Init(&hspi1);
	command_Execute("info"); //Muestra que se encontro en el bus
	uart_Print("type help\r\n> ");

	HAL_UART_Receive_IT(&huart2, &rx_byte, 1); //Empieza a escuchar la terminal
	init_timer3();
	init_timer4(); //Ultimo: las interrupciones empiezan con todo listo

	/* Regla de NO bloqueo: no hay HAL_Delay(), cada pasada procesa a lo sumo UN evento */
	while(1){

		//Safeguard: si el estado esta fuera de rango se recupera con STATE_ERROR
		if (current_state >= NUM_STATES) {
			current_state = STATE_ERROR;
			state_entry_flag = 1;
		}

		switch (current_state) {

		case STATE_IDLE: //Reposo: solo IDLE consume eventos
			if (state_entry_flag) {
				state_entry_flag = 0;
			}
			current_event = get_next_event();

			if (current_event == EV_ECHO) {
				current_state = STATE_ECHO;
				state_entry_flag = 1;
			}
			else if (current_event == EV_CMD_READY) {
				current_state = STATE_COMMAND;
				state_entry_flag = 1;
			}
			else if (current_event == EV_SAMPLE_TICK) {
				current_state = STATE_SAMPLE;
				state_entry_flag = 1;
			}
			else if (current_event == EV_BLINK_TICK) {
				current_state = STATE_BLINK;
				state_entry_flag = 1;
			}
			else if (current_event == EV_OLED_PAGE) {
				current_state = STATE_FLUSH;
				state_entry_flag = 1;
			}
			else if (current_event == EV_FRAME_TICK) {
				current_state = STATE_DRAW;
				state_entry_flag = 1;
			}
			break;

		case STATE_ECHO: //Devuelve las teclas para que se vean en la terminal
			if (state_entry_flag) {
				echo_Send();
				state_entry_flag = 0;
			}
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;

		case STATE_COMMAND: //Ejecuta el comando que llego
			if (state_entry_flag) {
				command_Execute(cmd_buf);
				uart_Print("> ");
				cmd_ready = 0; //Ya se puede recibir la siguiente linea
				state_entry_flag = 0;
			}
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;

		case STATE_SAMPLE: //Llego el tick del TIM3: nueva muestra del acelerometro
			if (state_entry_flag) {
				sample_Process();
				state_entry_flag = 0;
			}
			current_state = STATE_LEDS; //Con la muestra nueva se actualiza la tira
			state_entry_flag = 1;
			break;

		case STATE_LEDS: //Colores nuevos para la tira
			if (state_entry_flag) {
				leds_Update();
				state_entry_flag = 0;
			}
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;

		case STATE_BLINK: //Tick del blinky
			if (state_entry_flag) {
				led_Toggle();
				state_entry_flag = 0;
			}
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;

		case STATE_DRAW: //Dibuja el cuadro en el framebuffer y deja las 8 paginas pendientes
			if (state_entry_flag) {
				oled_Draw();
				pages_left = OLED_PAGES;
				state_entry_flag = 0;
			}
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;

		case STATE_FLUSH: //Una pagina por pasada (~12 ms), asi los demas eventos no esperan 100 ms
			if (state_entry_flag) {
				(void)oled_FlushStep();
				pages_left--;
				state_entry_flag = 0;
			}
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;

		case STATE_ERROR: //Comparte codigo con default: la recuperacion es la misma
		default:
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;
		}
	}
	return 0;
}

/* Funciones driver de la FSM (el COMO) */

//Convierte las banderas en UN evento. Prioridad: eco > comando > muestreo > blinky > OLED
Event_t get_next_event(void){
	if (echo_head != echo_tail) { //Primero el eco: asi el salto de linea sale antes de la respuesta
		return EV_ECHO;
	}
	if (cmd_ready == 1) { //Se baja en STATE_COMMAND, despues de usar cmd_buf
		return EV_CMD_READY;
	}
	if (sample_flag == 1) {
		sample_flag = 0;
		return EV_SAMPLE_TICK;
	}
	if (blink_flag == 1) {
		blink_flag = 0;
		return EV_BLINK_TICK;
	}
	if (pages_left > 0) { //Falta mandar parte del cuadro
		return EV_OLED_PAGE;
	}
	if (frame_flag == 1) {
		frame_flag = 0;
		if (oled_IsPresent()) { //Sin pantalla no se dibuja
			return EV_FRAME_TICK;
		}
	}
	return EV_NONE;
}

//Lee el MPU6050, guarda la muestra en la grafica y la manda al PC
void sample_Process(void){
	char line[64];
	int len;

	accel_ok = mpu6050_ReadAccel(&accel) ? 1 : 0; //6 bytes por I2C, unos 0,8 ms
	accel.x = (int16_t) (accel.x - zero_off[0]); //Se resta el cero que se fijo con el comando zero
	accel.y = (int16_t) (accel.y - zero_off[1]);
	accel.z = (int16_t) (accel.z - zero_off[2]);
	if (accel_ok && (mode == MODE_ACCEL)) {
		graph[0][graph_head] = accel.x;
		graph[1][graph_head] = accel.y;
		graph[2][graph_head] = accel.z;
		graph_head = (uint8_t)((graph_head + 1) % OLED_WIDTH); //Buffer circular
		if (graph_count < OLED_WIDTH) {
			graph_count++;
		}
	}

	/* Solo numeros separados por comas: es el formato que grafica CoolTerm en modo Chart
	 * (View -> Chart). Las respuestas de los comandos no tienen comas, asi no dañan la grafica */
	if ((stream_on == STREAM_ACCEL) && accel_ok) {
		len = snprintf(line, sizeof line, "%d,%d,%d\r\n", accel.x, accel.y, accel.z); //mg
		HAL_UART_Transmit(&huart2, (uint8_t *) line, (uint16_t) len, 100);
	}

	frame_count++;
	if (frame_count >= FRAMES_EVERY) { //Cada 100 ms un cuadro nuevo
		frame_count = 0;
		if (pages_left == 0) { //Solo si el anterior ya salio completo
			frame_flag = 1;
		}
	}
}

//Calcula el color de cada LED segun led_mode y lo manda por SPI + DMA
void leds_Update(void){
	rtc_time_t t;
	uint8_t i;
	uint8_t pos;
	uint8_t r, g, b;
	int32_t tilt;
	uint32_t level;

	level = ((uint32_t) bright_pct * LED_MAX_LEVEL) / 100; //Brillo del comando bright
	ws2812_SetBrightness((uint8_t) level);
	ws2812_Clear();

	if (led_mode == LED_COLOR) { //Los 5 del mismo color
		for (i = 0; i < WS2812_LED_COUNT; i++) {
			ws2812_SetPixel(i, led_rgb[0], led_rgb[1], led_rgb[2]);
		}
	}
	else if (led_mode == LED_RAINBOW) { //Cada LED corrido 51 posiciones (256 / 5) en la rueda de colores
		for (i = 0; i < WS2812_LED_COUNT; i++) {
			wheel_Color((uint8_t) ((HAL_GetTick() / 8) + (i * 51)), &r, &g, &b);
			ws2812_SetPixel(i, r, g, b);
		}
	}
	else if ((led_mode == LED_AUTO) && (mode == MODE_CLOCK)) { //Cada LED son 12 segundos del minuto
		(void)clock_Get(&t);
		pos = (uint8_t) (t.seconds / 12); //0 a 4
		for (i = 0; i < pos; i++) {
			ws2812_SetPixel(i, 0, 40, 255); //Los que ya pasaron en azul
		}
		ws2812_SetPixel(pos, 255, 255, 255); //El actual en blanco
	}
	else if (led_mode == LED_AUTO) { //Modo acelerometro: burbuja con la inclinacion en X
		if (accel_ok) {
			tilt = accel.x;
			if (tilt > 1000) {
				tilt = 1000;
			}
			if (tilt < -1000) {
				tilt = -1000;
			}
			pos = (uint8_t) (((tilt + 1000) * (WS2812_LED_COUNT - 1) + 1000) / 2000); //-1 g -> LED 0, +1 g -> LED 4
			if (abs(accel.x) < 150) {
				ws2812_SetPixel(pos, 0, 255, 0); //A nivel: verde
			}
			else {
				ws2812_SetPixel(pos, 255, 80, 0); //Inclinado: naranja
			}
		}
		else {
			ws2812_SetPixel(0, 255, 0, 0); //Sin MPU: un LED rojo
		}
	}
	//LED_OFF: se queda todo en 0
	(void)ws2812_Show(); //Si el envio anterior no termino, sale en la siguiente muestra
}

//Cambia el estado del LED de PH1
void led_Toggle(void){
	HAL_GPIO_TogglePin(GPIOH, GPIO_PIN_1);
}

//Dibuja el cuadro del modo actual en el framebuffer
void oled_Draw(void){
	oled_Clear();
	if (mode == MODE_CLOCK) {
		draw_Clock();
	}
	else if (mode == MODE_ACCEL) {
		draw_Accel();
	}
	else {
		draw_Leds();
	}
}

//Hora del Tiny RTC si contesta; si no, la del reloj por software. Devuelve true si es del RTC
bool clock_Get(rtc_time_t *t){
	if (ds1307_IsPresent() && ds1307_Read(t) && (t->month >= 1) && (t->month <= 12)) {
		return true;
	}
	soft_Get(t);
	return false;
}

/* Reloj por software: a soft_base se le suman los segundos que pasaron desde soft_base_tick.
 * Si se pasa de medianoche, la fecha avanza un dia (con los dias de cada mes y los bisiestos) */
void soft_Get(rtc_time_t *t){
	uint32_t total; //Segundos desde las 00:00:00 del dia de soft_base
	uint32_t days; //Dias completos que pasaron

	*t = soft_base;
	total = (uint32_t) soft_base.hours * 3600 + (uint32_t) soft_base.minutes * 60 + soft_base.seconds
	        + (HAL_GetTick() - soft_base_tick) / 1000;
	days = total / 86400;
	total = total % 86400;
	t->hours = (uint8_t) (total / 3600);
	t->minutes = (uint8_t) ((total / 60) % 60);
	t->seconds = (uint8_t) (total % 60);

	while (days > 0) { //Avanza la fecha dia por dia
		t->day++;
		if (t->day > days_In_Month(t->month, t->year)) {
			t->day = 1;
			t->month++;
			if (t->month > 12) {
				t->month = 1;
				t->year = (uint8_t) ((t->year + 1) % 100);
			}
		}
		days--;
	}
	t->weekday = weekday_Calc(t->day, t->month, t->year);
}

//Desde ahora el reloj por software cuenta a partir de t
void soft_Set(const rtc_time_t *t){
	soft_base = *t;
	soft_base.weekday = weekday_Calc(t->day, t->month, t->year);
	soft_base_tick = HAL_GetTick();
}

//__DATE__ = "Nov 28 2026" y __TIME__ = "00:11:23": los pone el compilador al compilar main.c
void build_Time(rtc_time_t *t){
	const char *months = "JanFebMarAprMayJunJulAugSepOctNovDec";
	const char *d = __DATE__;
	const char *h = __TIME__;
	uint8_t i;

	t->month = 1;
	for (i = 0; i < 12; i++) {
		if (strncmp(d, &months[i * 3], 3) == 0) {
			t->month = (uint8_t) (i + 1);
		}
	}
	t->day = (uint8_t) atoi(&d[4]); //" 8" o "28"
	t->year = (uint8_t) (atoi(&d[7]) % 100); //2026 -> 26
	t->hours = (uint8_t) atoi(&h[0]);
	t->minutes = (uint8_t) atoi(&h[3]);
	t->seconds = (uint8_t) atoi(&h[6]);
	t->weekday = weekday_Calc(t->day, t->month, t->year);
}

//Arranca el reloj por software con la hora de compilacion. Si el RTC contesta pero no tiene una fecha valida, tambien se la escribe
void clock_Init(void){
	rtc_time_t t;

	build_Time(&t);
	soft_Set(&t);
	if (ds1307_IsPresent()) {
		rtc_time_t r;
		if (!ds1307_Read(&r) || (r.year < 26) || (r.month < 1) || (r.month > 12) || (r.day < 1)) { //Nunca se puso en hora
			(void)ds1307_SetDate(t.day, t.month, t.year);
			(void)ds1307_SetTime(t.hours, t.minutes, t.seconds);
		}
	}
}

uint8_t days_In_Month(uint8_t month, uint8_t year){
	const uint8_t days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};

	if ((month == 2) && ((year % 4) == 0)) { //Bisiesto (entre 2001 y 2099 basta con dividir por 4)
		return 29;
	}
	return days[(month - 1) % 12];
}

//Metodo de Sakamoto. Devuelve 1 = lunes ... 7 = domingo
uint8_t weekday_Calc(uint8_t day, uint8_t month, uint8_t year){
	const uint8_t offset[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
	uint32_t y = 2000 + year;
	uint32_t w;

	if (month < 3) {
		y--;
	}
	w = (y + y / 4 - y / 100 + y / 400 + offset[(month - 1) % 12] + day) % 7; //0 = domingo
	return (w == 0) ? 7 : (uint8_t) w;
}

//Modo hora: HH:MM:SS grande; abajo la fecha (RTC) o el aviso de reloj por software
void draw_Clock(void){
	rtc_time_t t;
	char text[24];
	bool from_rtc = clock_Get(&t);
	int16_t x;

	oled_DrawString(0, 0, "MODO HORA", 1);
	oled_DrawString(from_rtc ? 110 : 80, 0, from_rtc ? "RTC" : "SIN RTC", 1);
	oled_DrawHLine(0, 127, 9, 2);

	snprintf(text, sizeof text, "%02u:%02u:%02u", t.hours, t.minutes, t.seconds);
	oled_DrawString(16, 16, text, 2); //8 letras x 12 px = 96 px, centrado

	x = (int16_t) ((128 - 6 * strlen(day_names[t.weekday <= 7 ? t.weekday : 0])) / 2); //Centra el nombre del dia
	oled_DrawString(x, 37, day_names[t.weekday <= 7 ? t.weekday : 0], 1);
	snprintf(text, sizeof text, "%02u/%02u/%02u", t.day, t.month, t.year);
	oled_DrawString(16, 48, text, 2); //DD/MM/AA en escala 2
}

//Modo acelerometro: valores arriba y grafica que se desplaza abajo
void draw_Accel(void){
	char text[32];
	char gx[8], gy[8], gz[8];
	uint8_t axis;

	if (!accel_ok) {
		oled_DrawString(0, 0, "MODO ACELEROMETRO", 1);
		oled_DrawString(4, 24, "MPU6050 no responde", 1);
		oled_DrawString(4, 36, "AD0 a 3.3V -> 0x69", 1);
		return;
	}
	format_G(gx, sizeof gx, accel.x);
	format_G(gy, sizeof gy, accel.y);
	format_G(gz, sizeof gz, accel.z);
	if (graph_axis == 3) {
		snprintf(text, sizeof text, "X%s Y%s Z%s", gx, gy, gz); //20 letras = 120 px
	}
	else {
		snprintf(text, sizeof text, "EJE %c  %s g", 'X' + graph_axis, graph_axis == 0 ? gx : (graph_axis == 1 ? gy : gz));
	}
	oled_DrawString(0, 0, text, 1);

	oled_DrawHLine(0, 127, GRAPH_CENTER, 4); //0 g punteado
	oled_DrawHLine(0, 3, GRAPH_CENTER - GRAPH_HALF / 2, 1); //Marca de +1 g
	oled_DrawHLine(0, 3, GRAPH_CENTER + GRAPH_HALF / 2, 1); //Marca de -1 g
	for (axis = 0; axis < 3; axis++) {
		if ((graph_axis == 3) || (graph_axis == axis)) {
			draw_Trace(axis);
		}
	}
}

//Une cada muestra con la anterior con una linea vertical; la mas nueva a la derecha
void draw_Trace(uint8_t axis){
	uint8_t x;
	uint8_t index;
	int16_t y;
	int16_t y_prev = 0;

	for (x = 0; x < graph_count; x++) {
		index = (uint8_t) ((graph_head + OLED_WIDTH - graph_count + x) % OLED_WIDTH); //De la mas vieja a la mas nueva
		y = (int16_t) (GRAPH_CENTER - ((int32_t) graph[axis][index] * GRAPH_HALF) / 2000); //+-2 g ocupan toda la altura
		if (y < GRAPH_TOP) {
			y = GRAPH_TOP;
		}
		if (y > GRAPH_BOTTOM) {
			y = GRAPH_BOTTOM;
		}
		oled_DrawVLine((int16_t) (OLED_WIDTH - graph_count + x), (x == 0) ? y : y_prev, y);
		y_prev = y;
	}
	if ((graph_count > 0) && (graph_axis == 3)) { //Con los tres ejes se marca cual es cual
		y = (int16_t) (y_prev - 9);
		if (y < GRAPH_TOP) {
			y = (int16_t) (y_prev + 2);
		}
		oled_DrawChar((int16_t) (114 - axis * 7), y, (char) ('X' + axis), 1);
	}
}

/* Modo LED:
 *   MODO LED            30%
 *   -----------------------
 *   [##] [  ] [##] [##] [  ]     5 cuadros: lleno = encendido, vacio = apagado
 *    R    -    G    B    -       color de cada LED
 *   Modo: COLOR
 */
void draw_Leds(void){
	const char *mode_names[4] = {"AUTO", "COLOR", "ARCOIRIS", "APAGADA"}; //Mismo orden que LedMode_t
	const char color_names[8] = {'-', 'B', 'G', 'C', 'R', 'M', 'Y', 'W'}; //Indice = 4*R + 2*G + B
	char text[24];
	uint8_t i;
	uint8_t r, g, b;
	uint8_t code;
	int16_t x0;
	int16_t x;

	oled_DrawString(0, 0, "MODO LED", 1);
	snprintf(text, sizeof text, "%3d%%", bright_pct);
	oled_DrawString(104, 0, text, 1);
	oled_DrawHLine(0, 127, 9, 2);

	for (i = 0; i < WS2812_LED_COUNT; i++) {
		ws2812_GetPixel(i, &r, &g, &b);
		code = (uint8_t) (((r > 60) ? 4 : 0) + ((g > 60) ? 2 : 0) + ((b > 60) ? 1 : 0)); //Que canales estan prendidos
		x0 = (int16_t) (6 + i * 24); //5 cuadros de 20 px con 4 px de separacion: 6 + 116 + 6 = 128
		if ((code != 0) && (bright_pct > 0)) { //Encendido: cuadro lleno
			for (x = x0; x < x0 + 20; x++) {
				oled_DrawVLine(x, 14, 33);
			}
		}
		else { //Apagado: solo el borde
			oled_DrawHLine(x0, (int16_t) (x0 + 19), 14, 1);
			oled_DrawHLine(x0, (int16_t) (x0 + 19), 33, 1);
			oled_DrawVLine(x0, 14, 33);
			oled_DrawVLine((int16_t) (x0 + 19), 14, 33);
		}
		oled_DrawChar((int16_t) (x0 + 8), 37, color_names[code], 1); //Letra del color debajo
	}

	snprintf(text, sizeof text, "Modo: %s", mode_names[led_mode]);
	oled_DrawString(0, 52, text, 1);
}

//980 -> "+0.98", -1500 -> "-1.50"
void format_G(char *out, size_t size, int16_t mg){
	long v = mg;
	snprintf(out, size, "%c%ld.%02ld", v < 0 ? '-' : '+', labs(v) / 1000, (labs(v) % 1000) / 10);
}

//Rueda de colores: 0..84 rojo->verde, 85..169 verde->azul, 170..255 azul->rojo
void wheel_Color(uint8_t pos, uint8_t *r, uint8_t *g, uint8_t *b){
	if (pos < 85) {
		*r = (uint8_t) (255 - pos * 3); *g = (uint8_t) (pos * 3); *b = 0;
	}
	else if (pos < 170) {
		pos -= 85;
		*r = 0; *g = (uint8_t) (255 - pos * 3); *b = (uint8_t) (pos * 3);
	}
	else {
		pos -= 170;
		*r = (uint8_t) (pos * 3); *g = 0; *b = (uint8_t) (255 - pos * 3);
	}
}

//Envia un texto por la USART2 y espera a que salga (timeout 100 ms)
void uart_Print(const char *text){
	HAL_UART_Transmit(&huart2, (uint8_t *) text, (uint16_t) strlen(text), 100);
}

//La llama el callback de la UART: guarda una tecla en el buffer circular del eco
void echo_Push(char c){
	uint8_t next = (uint8_t) ((echo_head + 1) % sizeof echo_buf);

	if (next != echo_tail) { //Si el buffer esta lleno, la tecla no se devuelve (pero si se recibe)
		echo_buf[echo_head] = c;
		echo_head = next;
	}
}

//Envia de una vez todas las teclas pendientes del eco
void echo_Send(void){
	char out[32];
	uint8_t n = 0;

	while ((echo_tail != echo_head) && (n < sizeof out)) {
		out[n] = echo_buf[echo_tail];
		echo_tail = (uint8_t) ((echo_tail + 1) % sizeof echo_buf);
		n++;
	}
	HAL_UART_Transmit(&huart2, (uint8_t *) out, n, 100);
}

//Interpreta una linea de la terminal. Cada comando responde con una linea
void command_Execute(char *line){
	char msg[128];
	char word[12] = "";
	char arg[16] = "";
	unsigned h, m, s, r, g, b;
	int n;
	uint8_t addr;

	n = sscanf(line, "%11s %15s", word, arg); //Primera palabra y primer argumento

	if (strcmp(word, "help") == 0) {
		uart_Print("Comandos:\r\n"
		           "  info               estado de los relojes y de los modulos\r\n"
		           "  mco                muestra la fuente y el preescaler del MCO1 (PA8)\r\n"
		           "  mco hsi|lse|pll    cambia la senal que sale por el MCO1\r\n"
		           "  mco div 1..5       cambia el preescaler del MCO1\r\n"
		           "  scan               direcciones que contestan en I2C1 y en I2C2\r\n"
		           "  mode clock         pantalla en modo hora\r\n"
		           "  mode accel         pantalla en modo acelerometro\r\n"
		           "  mode led           pantalla con el estado de la tira\r\n"
		           "  time HH:MM:SS      pone la hora\r\n"
		           "  date DD/MM/AA      pone la fecha\r\n"
		           "  accel              lee el MPU6050 una vez (en g)\r\n"
		           "  axis x|y|z|all     eje que se grafica en la OLED\r\n"
		           "  zero               la posicion actual queda como X=0 Y=0 Z=0\r\n"
		           "  zero off           vuelve a las medidas reales\r\n"
		           "  stream accel       X Y Z (mg) para la grafica de CoolTerm\r\n"
		           "  stream off         deja de enviar datos\r\n");
		uart_Print("  led red|green|blue|white|rainbow|off|auto\r\n"
		           "  led R G B          color con numeros de 0 a 255\r\n"
		           "  bright 0..100      brillo de la tira en %\r\n");
	}
	else if (strcmp(word, "info") == 0) { //Una linea por cada cosa, como la salida del taller del joystick
		snprintf(msg, sizeof msg, "SYSCLK: %lu MHz (PLL desde HSI)   APB1: %lu MHz   APB2: %lu MHz\r\n",
		         (unsigned long) (HAL_RCC_GetSysClockFreq() / 1000000), (unsigned long) (HAL_RCC_GetPCLK1Freq() / 1000000),
		         (unsigned long) (HAL_RCC_GetPCLK2Freq() / 1000000));
		uart_Print(msg);
		mco_Print();
		snprintf(msg, sizeof msg, "OLED     (0x3C): %s\r\n", oled_IsPresent() ? "conectada" : "no responde");
		uart_Print(msg);
		if (mpu6050_IsPresent()) {
			snprintf(msg, sizeof msg, "MPU6050  (0x%02X): conectado (I2C1)\r\n", mpu6050_GetAddr());
		}
		else {
			snprintf(msg, sizeof msg, "MPU6050  (0x68/0x69): no responde (I2C1: PB8 PB9)\r\n");
		}
		uart_Print(msg);
		snprintf(msg, sizeof msg, "Tiny RTC (0x68): %s\r\n", ds1307_IsPresent() ? "conectado (I2C2)" : "no responde en I2C2: PB10 PB3 (se usa el reloj del micro)");
		uart_Print(msg);
		{
			rtc_time_t t;
			bool from_rtc = clock_Get(&t);
			snprintf(msg, sizeof msg, "Fecha y hora: %s %02u/%02u/20%02u %02u:%02u:%02u (%s)\r\n",
			         day_names[t.weekday <= 7 ? t.weekday : 0], t.day, t.month, t.year,
			         t.hours, t.minutes, t.seconds, from_rtc ? "Tiny RTC" : "reloj del micro");
			uart_Print(msg);
		}
		snprintf(msg, sizeof msg, "Modo: %s   Stream: %s   Cero: %s\r\n", mode == MODE_CLOCK ? "HORA" : (mode == MODE_ACCEL ? "ACELEROMETRO" : "LED"),
		         stream_on == STREAM_ACCEL ? "ACCEL" : "OFF", (zero_off[0] || zero_off[1] || zero_off[2]) ? "fijado" : "real");
		uart_Print(msg);
	}
	else if (strcmp(word, "accel") == 0) { //Lectura unica del MPU6050, sirve para probarlo sin la OLED
		accel_t a;
		char gx[8], gy[8], gz[8];

		if (!mpu6050_IsPresent()) { //Si se conecto despues del reset, se intenta otra vez
			(void)mpu6050_Init(&hi2c1);
		}
		if (mpu6050_ReadAccel(&a)) {
			a.x = (int16_t) (a.x - zero_off[0]); //Con el cero del comando zero
			a.y = (int16_t) (a.y - zero_off[1]);
			a.z = (int16_t) (a.z - zero_off[2]);
			format_G(gx, sizeof gx, a.x);
			format_G(gy, sizeof gy, a.y);
			format_G(gz, sizeof gz, a.z);
			snprintf(msg, sizeof msg, "X=%s g  Y=%s g  Z=%s g\r\n", gx, gy, gz);
			uart_Print(msg);
		}
		else {
			uart_Print("MPU6050 no responde en 0x68 ni en 0x69: revisa VCC - GND - SDA (PB9) - SCL (PB8)\r\n");
		}
	}
	else if (strcmp(word, "scan") == 0) { //Pregunta en las 127 direcciones de cada bus quien contesta ACK
		uart_Print("I2C1 (PB8 PB9, 400 kHz):");
		for (addr = 1; addr < 128; addr++) {
			if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t) (addr << 1), 1, 5) == HAL_OK) {
				snprintf(msg, sizeof msg, " 0x%02X", addr);
				uart_Print(msg);
			}
		}
		uart_Print("\r\nI2C2 (PB10 PB3, 100 kHz):");
		for (addr = 1; addr < 128; addr++) {
			if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t) (addr << 1), 1, 5) == HAL_OK) {
				snprintf(msg, sizeof msg, " 0x%02X", addr);
				uart_Print(msg);
			}
		}
		uart_Print("\r\n");
	}
	else if ((strcmp(word, "mode") == 0) && (n == 2)) {
		if (strcmp(arg, "clock") == 0) {
			mode = MODE_CLOCK;
		}
		else if (strcmp(arg, "accel") == 0) {
			mode = MODE_ACCEL;
			graph_count = 0; //Grafica limpia
		}
		else if (strcmp(arg, "led") == 0) {
			mode = MODE_LED;
		}
		else {
			uart_Print("usage: mode clock|accel|led\r\n");
			return;
		}
		snprintf(msg, sizeof msg, "ok: mode %s\r\n", mode == MODE_CLOCK ? "clock" : (mode == MODE_ACCEL ? "accel" : "led"));
		uart_Print(msg);
	}
	else if ((strcmp(word, "time") == 0) && (sscanf(arg, "%u:%u:%u", &h, &m, &s) == 3) && (h < 24) && (m < 60) && (s < 60)) {
		rtc_time_t t;

		soft_Get(&t); //Se conserva la fecha, solo cambia la hora
		t.hours = (uint8_t) h; t.minutes = (uint8_t) m; t.seconds = (uint8_t) s;
		soft_Set(&t);
		if (ds1307_IsPresent() && ds1307_SetTime((uint8_t) h, (uint8_t) m, (uint8_t) s)) {
			uart_Print("ok: hora puesta en el Tiny RTC\r\n");
		}
		else {
			uart_Print("ok: hora puesta en el reloj del micro (sin RTC)\r\n");
		}
	}
	else if ((strcmp(word, "date") == 0) && (sscanf(arg, "%u/%u/%u", &h, &m, &s) == 3)) { //date DD/MM/AA o DD/MM/AAAA
		rtc_time_t t;

		if (s >= 2000) {
			s -= 2000;
		}
		if ((m < 1) || (m > 12) || (s > 99) || (h < 1) || (h > days_In_Month((uint8_t) m, (uint8_t) s))) {
			uart_Print("error: fecha invalida (date DD/MM/AA)\r\n");
			return;
		}
		soft_Get(&t); //Se conserva la hora, solo cambia la fecha
		t.day = (uint8_t) h; t.month = (uint8_t) m; t.year = (uint8_t) s;
		soft_Set(&t);
		if (ds1307_IsPresent() && ds1307_SetDate((uint8_t) h, (uint8_t) m, (uint8_t) s)) {
			uart_Print("ok: fecha puesta en el Tiny RTC\r\n");
		}
		else {
			uart_Print("ok: fecha puesta en el reloj del micro (sin RTC)\r\n");
		}
	}
	else if ((strcmp(word, "axis") == 0) && (n == 2)) {
		if (strcmp(arg, "x") == 0) graph_axis = 0;
		else if (strcmp(arg, "y") == 0) graph_axis = 1;
		else if (strcmp(arg, "z") == 0) graph_axis = 2;
		else graph_axis = 3;
		uart_Print("ok: axis\r\n");
	}
	else if (strcmp(word, "zero") == 0) { //zero: la posicion actual pasa a ser X=0, Y=0, Z=0. zero off: vuelve a las medidas reales
		accel_t a;
		int32_t sum[3] = {0, 0, 0};
		uint8_t i;

		if ((n == 2) && (strcmp(arg, "off") == 0)) {
			zero_off[0] = 0; zero_off[1] = 0; zero_off[2] = 0;
			graph_count = 0;
			uart_Print("ok: zero off (medidas reales: Z = +1 g en reposo)\r\n");
			return;
		}
		for (i = 0; i < 16; i++) { //Promedio de 16 lecturas para que el cero no quede con ruido
			if (!mpu6050_ReadAccel(&a)) {
				uart_Print("error: MPU6050 no responde\r\n");
				return;
			}
			sum[0] += a.x; sum[1] += a.y; sum[2] += a.z;
			HAL_Delay(10); //El MPU da una muestra nueva cada 10 ms (160 ms en total, solo al pedir zero)
		}
		zero_off[0] = (int16_t) (sum[0] / 16);
		zero_off[1] = (int16_t) (sum[1] / 16);
		zero_off[2] = (int16_t) (sum[2] / 16);
		graph_count = 0; //Grafica limpia desde el nuevo cero
		snprintf(msg, sizeof msg, "ok: cero fijado (se resta X=%d Y=%d Z=%d mg)\r\n", zero_off[0], zero_off[1], zero_off[2]);
		uart_Print(msg);
	}
	else if ((strcmp(word, "stream") == 0) && (n == 2)) {
		if ((strcmp(arg, "accel") == 0) || (strcmp(arg, "on") == 0)) {
			stream_on = STREAM_ACCEL;
			uart_Print("ok: stream accel (X Y Z en mg) -> View > Chart en CoolTerm\r\n");
		}
		else {
			stream_on = 0;
			uart_Print("ok: stream off\r\n");
		}
	}
	else if ((strcmp(word, "led") == 0) && (sscanf(line, "led %u %u %u", &r, &g, &b) == 3) && (r < 256) && (g < 256) && (b < 256)) {
		led_mode = LED_COLOR; led_rgb[0] = (uint8_t) r; led_rgb[1] = (uint8_t) g; led_rgb[2] = (uint8_t) b;
		uart_Print("ok: led color\r\n");
	}
	else if ((strcmp(word, "led") == 0) && (n == 2)) {
		if (strcmp(arg, "auto") == 0) led_mode = LED_AUTO;
		else if (strcmp(arg, "off") == 0) led_mode = LED_OFF;
		else if (strcmp(arg, "rainbow") == 0) led_mode = LED_RAINBOW;
		else if (strcmp(arg, "red") == 0) { led_mode = LED_COLOR; led_rgb[0] = 255; led_rgb[1] = 0; led_rgb[2] = 0; }
		else if (strcmp(arg, "green") == 0) { led_mode = LED_COLOR; led_rgb[0] = 0; led_rgb[1] = 255; led_rgb[2] = 0; }
		else if (strcmp(arg, "blue") == 0) { led_mode = LED_COLOR; led_rgb[0] = 0; led_rgb[1] = 0; led_rgb[2] = 255; }
		else if (strcmp(arg, "white") == 0) { led_mode = LED_COLOR; led_rgb[0] = 255; led_rgb[1] = 255; led_rgb[2] = 255; }
		else { uart_Print("usage: led auto|off|rainbow|red|green|blue|white|R G B\r\n"); return; }
		uart_Print("ok: led\r\n");
	}
	else if ((strcmp(word, "bright") == 0) && (n == 2)) {
		if ((sscanf(arg, "%u", &h) == 1) && (h <= 100)) {
			bright_pct = (int16_t) h;
			uart_Print("ok: bright\r\n");
		}
		else {
			uart_Print("usage: bright 0..100\r\n");
		}
	}
	else if (strcmp(word, "mco") == 0) { //mco | mco hsi|lse|pll | mco div 1..5
		if (n == 1) { //Solo "mco": muestra la configuracion actual
			mco_Print();
		}
		else if (strcmp(arg, "hsi") == 0) {
			mco_Set(RCC_MCO1SOURCE_HSI, mco_div);
			mco_Print();
		}
		else if (strcmp(arg, "lse") == 0) {
			if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == RESET) { //El cristal de 32.768 kHz no arranco
				uart_Print("error: el LSE no esta corriendo (revisa el cristal X2 de la Nucleo)\r\n");
			}
			else {
				mco_Set(RCC_MCO1SOURCE_LSE, mco_div);
				mco_Print();
			}
		}
		else if (strcmp(arg, "pll") == 0) {
			mco_Set(RCC_MCO1SOURCE_PLLCLK, mco_div);
			mco_Print();
		}
		else if ((strcmp(arg, "div") == 0) && (sscanf(line, "mco div %u", &h) == 1) && (h >= 1) && (h <= 5)) {
			mco_Set(mco_source, mco_div_table[h - 1]);
			mco_Print();
		}
		else {
			uart_Print("usage: mco | mco hsi|lse|pll | mco div 1..5\r\n");
		}
	}
	else if (n > 0) {
		uart_Print("error: unknown command or bad arguments (type help)\r\n");
	}
}

/* Funciones de inicializacion del hardware */

/* 100 MHz con el PLL alimentado por el HSI, y el LSE (32.768 kHz) encendido para el MCO1.
 * SYSCLK = HSI / PLLM x PLLN / PLLP = 16 MHz / 8 x 100 / 2 = 100 MHz */
void SystemClock_Config(void){
	RCC_OscInitTypeDef osc = {0};
	RCC_ClkInitTypeDef clk = {0};

	__HAL_RCC_PWR_CLK_ENABLE(); //Reloj del controlador de energia (PWR)
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1); //Escala 1: permite llegar a 100 MHz

	osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
	osc.HSIState = RCC_HSI_ON;
	osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	osc.PLL.PLLState = RCC_PLL_ON;
	osc.PLL.PLLSource = RCC_PLLSOURCE_HSI; //El PLL se alimenta con el HSI de 16 MHz
	osc.PLL.PLLM = 8; //16 MHz / 8 = 2 MHz a la entrada del VCO (rango 1..2 MHz)
	osc.PLL.PLLN = 100; //2 MHz x 100 = 200 MHz en el VCO (rango 100..432 MHz)
	osc.PLL.PLLP = RCC_PLLP_DIV2; //200 MHz / 2 = 100 MHz -> SYSCLK
	osc.PLL.PLLQ = 4; //200 MHz / 4 = 50 MHz (salida para USB/SDIO, no se usa)
	if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
		Error_Handler();
	}

	clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; //El sistema corre con la salida del PLL
	clk.AHBCLKDivider = RCC_SYSCLK_DIV1; //HCLK = 100 MHz
	clk.APB1CLKDivider = RCC_HCLK_DIV2; //APB1 = 50 MHz, su maximo (USART2, I2C1, TIM3, TIM4)
	clk.APB2CLKDivider = RCC_HCLK_DIV1; //APB2 = 100 MHz (SPI1)
	if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) { //3 estados de espera para 90..100 MHz a 3.3 V
		Error_Handler();
	}

	/* LSE: cristal de 32.768 kHz (X2 en la Nucleo). Vive en el dominio de respaldo, que esta
	 * protegido contra escritura: primero hay que habilitar el acceso. Si el cristal no arranca
	 * no se llama a Error_Handler: el resto del programa sigue y "mco lse" avisa el problema */
	HAL_PWR_EnableBkUpAccess();
	osc.OscillatorType = RCC_OSCILLATORTYPE_LSE;
	osc.LSEState = RCC_LSE_ON;
	osc.PLL.PLLState = RCC_PLL_NONE; //No tocar el PLL que ya esta corriendo
	(void)HAL_RCC_OscConfig(&osc);
}

void init_GPIO(void){
	GPIO_InitTypeDef gpio = {0};

	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOH_CLK_ENABLE(); //Igual a RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN

	/*
	PH1 (Blinky)
	*/
	gpio.Pin = GPIO_PIN_1;
	gpio.Mode = GPIO_MODE_OUTPUT_PP; //Salida push-pull
	gpio.Pull = GPIO_NOPULL;
	gpio.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOH, &gpio);
	HAL_GPIO_WritePin(GPIOH, GPIO_PIN_1, GPIO_PIN_SET); //Inicia encendido

	/*
	USART2 (PA2 = TX, PA3 = RX) en AF07
	*/
	gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
	gpio.Mode = GPIO_MODE_AF_PP;
	gpio.Pull = GPIO_PULLUP; //La linea UART en reposo esta en 1
	gpio.Speed = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF7_USART2;
	HAL_GPIO_Init(GPIOA, &gpio);

	/*
	SPI1_MOSI en PA7, AF05. SCK (PA5) y MISO (PA6) no se sacan: solo se necesita el MOSI
	*/
	gpio.Pin = GPIO_PIN_7;
	gpio.Mode = GPIO_MODE_AF_PP;
	gpio.Pull = GPIO_PULLDOWN; //En bajo mientras el SPI no maneja el pin: la tira no ve basura
	gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH; //Flancos rapidos, los pulsos son de cientos de ns
	gpio.Alternate = GPIO_AF5_SPI1;
	HAL_GPIO_Init(GPIOA, &gpio);
}

/* MCO1 en PA8: HAL_RCC_MCOConfig pone PA8 en funcion alterna AF00 y escribe los campos
 * MCO1 (fuente) y MCO1PRE (preescaler) del registro RCC_CFGR */
void init_MCO1(void){
	mco_Set(RCC_MCO1SOURCE_PLLCLK, RCC_MCODIV_5); //PLL 100 MHz / 5 = 20 MHz, facil de ver en el osciloscopio
}

//Cambia la fuente y el preescaler del MCO1 y los recuerda para el comando mco
void mco_Set(uint32_t source, uint32_t div){
	HAL_RCC_MCOConfig(RCC_MCO1, source, div);
	mco_source = source;
	mco_div = div;
}

//Imprime la fuente, el preescaler y la frecuencia que deberia medirse en PA8
void mco_Print(void){
	char msg[96];
	const char *name = "PLL";
	uint32_t f_in = HAL_RCC_GetSysClockFreq(); //El PLL es el SYSCLK
	uint8_t div_n = 1;
	uint8_t i;

	if (mco_source == RCC_MCO1SOURCE_HSI) {
		name = "HSI";
		f_in = HSI_VALUE; //16 MHz
	}
	else if (mco_source == RCC_MCO1SOURCE_LSE) {
		name = "LSE";
		f_in = LSE_VALUE; //32768 Hz
	}
	for (i = 0; i < 5; i++) { //Busca el numero del preescaler (1..5)
		if (mco_div_table[i] == mco_div) {
			div_n = (uint8_t) (i + 1);
		}
	}
	snprintf(msg, sizeof msg, "MCO1 (PA8): %s / %u = %lu Hz\r\n", name, div_n, (unsigned long) (f_in / div_n));
	uart_Print(msg);
}

void init_USART2(void){
	__HAL_RCC_USART2_CLK_ENABLE();

	huart2.Instance = USART2;
	huart2.Init.BaudRate = 115200;
	huart2.Init.WordLength = UART_WORDLENGTH_8B;
	huart2.Init.StopBits = UART_STOPBITS_1;
	huart2.Init.Parity = UART_PARITY_NONE; //8N1
	huart2.Init.Mode = UART_MODE_TX_RX;
	huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart2.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart2) != HAL_OK) {
		Error_Handler();
	}

	HAL_NVIC_SetPriority(USART2_IRQn, 1, 0); //Recepcion por interrupcion
	HAL_NVIC_EnableIRQ(USART2_IRQn);
}

//I2C1 en PB8 (SCL) y PB9 (SDA), 400 kHz: pantalla y acelerometro
void init_I2C1(void){
	GPIO_InitTypeDef gpio = {0};

	i2c_BusRecovery(GPIOB, GPIO_PIN_8, GPIO_PIN_9); //Por si un esclavo quedo sosteniendo SDA despues de un reset

	gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
	gpio.Mode = GPIO_MODE_AF_OD; //I2C siempre es open-drain
	gpio.Pull = GPIO_PULLUP; //Pull-up interno debil; los modulos traen las suyas
	gpio.Speed = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF4_I2C1;
	HAL_GPIO_Init(GPIOB, &gpio);

	__HAL_RCC_I2C1_CLK_ENABLE();
	__HAL_RCC_I2C1_FORCE_RESET(); //Reset del periferico por si quedo en un estado raro
	__HAL_RCC_I2C1_RELEASE_RESET();

	hi2c1.Instance = I2C1;
	hi2c1.Init.ClockSpeed = 400000; //Modo rapido: la OLED y el MPU6050 lo soportan (una pagina de la OLED: ~3 ms)
	hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
		Error_Handler();
	}
}

/* I2C2 en PB10 (SCL, AF04) y PB3 (SDA, AF09), 100 kHz: solo el Tiny RTC.
 * Va aparte porque el DS1307 no funciona por encima de 100 kHz, y asi el acelerometro
 * puede usar I2C1 a 400 kHz. PB10 y PB3 toleran 5 V (las pull-ups del modulo van a 5 V) */
void init_I2C2(void){
	GPIO_InitTypeDef gpio = {0};

	i2c_BusRecovery(GPIOB, GPIO_PIN_10, GPIO_PIN_3);

	gpio.Pin = GPIO_PIN_10; //SCL
	gpio.Mode = GPIO_MODE_AF_OD;
	gpio.Pull = GPIO_PULLUP;
	gpio.Speed = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF4_I2C2; //PB10 = I2C2_SCL en AF04
	HAL_GPIO_Init(GPIOB, &gpio);
	gpio.Pin = GPIO_PIN_3; //SDA
	gpio.Alternate = GPIO_AF9_I2C2; //PB3 = I2C2_SDA en AF09 (no en AF04)
	HAL_GPIO_Init(GPIOB, &gpio);

	__HAL_RCC_I2C2_CLK_ENABLE();
	__HAL_RCC_I2C2_FORCE_RESET();
	__HAL_RCC_I2C2_RELEASE_RESET();

	hi2c2.Instance = I2C2;
	hi2c2.Init.ClockSpeed = 100000; //Modo estandar: el maximo del DS1307
	hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c2.Init.OwnAddress1 = 0;
	hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c2.Init.OwnAddress2 = 0;
	hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
		Error_Handler();
	}
}

//9 pulsos de SCL con SDA suelta y un STOP: el esclavo termina su byte y suelta el bus
void i2c_BusRecovery(GPIO_TypeDef *port, uint16_t scl, uint16_t sda){
	GPIO_InitTypeDef gpio = {0};
	uint8_t i;

	HAL_GPIO_WritePin(port, scl | sda, GPIO_PIN_SET);
	gpio.Pin = scl | sda;
	gpio.Mode = GPIO_MODE_OUTPUT_OD;
	gpio.Pull = GPIO_PULLUP;
	gpio.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(port, &gpio);

	for (i = 0; i < 9; i++) {
		HAL_GPIO_WritePin(port, scl, GPIO_PIN_RESET);
		HAL_Delay(1); //Solo al arrancar, antes de la FSM
		HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);
		HAL_Delay(1);
	}
	HAL_GPIO_WritePin(port, sda, GPIO_PIN_RESET); //STOP: SDA sube con SCL en alto
	HAL_Delay(1);
	HAL_GPIO_WritePin(port, sda, GPIO_PIN_SET);
	HAL_Delay(1);
}

//SPI1 maestro a 6.25 MHz, solo se usa MOSI, transmision por DMA2 stream 3 canal 3
void init_SPI1(void){
	__HAL_RCC_SPI1_CLK_ENABLE();
	__HAL_RCC_DMA2_CLK_ENABLE();

	hspi1.Instance = SPI1;
	hspi1.Init.Mode = SPI_MODE_MASTER;
	hspi1.Init.Direction = SPI_DIRECTION_2LINES;
	hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
	hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
	hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
	hspi1.Init.NSS = SPI_NSS_SOFT;
	hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; //APB2 100 MHz / 16 = 6.25 MHz -> 160 ns por bit
	hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
	hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
	hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
	hspi1.Init.CRCPolynomial = 10;
	if (HAL_SPI_Init(&hspi1) != HAL_OK) {
		Error_Handler();
	}

	hdma_spi1_tx.Instance = DMA2_Stream3; //SPI1_TX: DMA2, stream 3, canal 3
	hdma_spi1_tx.Init.Channel = DMA_CHANNEL_3;
	hdma_spi1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
	hdma_spi1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
	hdma_spi1_tx.Init.MemInc = DMA_MINC_ENABLE;
	hdma_spi1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_spi1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
	hdma_spi1_tx.Init.Mode = DMA_NORMAL;
	hdma_spi1_tx.Init.Priority = DMA_PRIORITY_HIGH; //Un retraso partiria un pulso de la tira
	hdma_spi1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_spi1_tx) != HAL_OK) {
		Error_Handler();
	}
	__HAL_LINKDMA(&hspi1, hdmatx, hdma_spi1_tx); //El handle del SPI conoce su DMA

	HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
	HAL_NVIC_SetPriority(SPI1_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

//TIM3: evento de actualizacion cada 50 ms (periodo de muestreo). Reloj de TIM3 = 2 x APB1 = 100 MHz
void init_timer3(void){
	__HAL_RCC_TIM3_CLK_ENABLE();

	htim3.Instance = TIM3;
	htim3.Init.Prescaler = 10000 - 1; //100 MHz / 10000 = 10 kHz -> tick de 0.1 ms
	htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim3.Init.Period = (SAMPLE_MS * 10) - 1; //500 ticks de 0.1 ms = 50 ms
	htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	HAL_TIM_Base_Init(&htim3);

	HAL_NVIC_SetPriority(TIM3_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(TIM3_IRQn);
	HAL_TIM_Base_Start_IT(&htim3);
}

//TIM4: evento de actualizacion cada 250 ms (blinky)
void init_timer4(void){
	__HAL_RCC_TIM4_CLK_ENABLE();

	htim4.Instance = TIM4;
	htim4.Init.Prescaler = 10000 - 1; //Reloj de TIM4 = 2 x APB1 = 100 MHz; / 10000 = 10 kHz (0.1 ms)
	htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim4.Init.Period = 2500 - 1; //2500 ticks de 0.1 ms = 250 ms
	htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	HAL_TIM_Base_Init(&htim4);

	HAL_NVIC_SetPriority(TIM4_IRQn, 3, 0);
	HAL_NVIC_EnableIRQ(TIM4_IRQn);
	HAL_TIM_Base_Start_IT(&htim4);
}

//Trampa: apaga las interrupciones y se queda aqui (el LED de PH1 deja de parpadear)
void Error_Handler(void){
	__disable_irq();
	while (1) {
	}
}

/* Callbacks de la HAL (solo registran el evento y regresan, sin logica de la FSM) */

//Compartida por todos los timers: siempre revisar htim->Instance
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
	if (htim->Instance == TIM3) {
		sample_flag = 1;
	}
	else if (htim->Instance == TIM4) {
		blink_flag = 1;
	}
}

//Llego un byte por la UART: arma la linea y con Enter se la pasa a la FSM
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	if (huart->Instance == USART2) {
		if ((rx_byte == '\r') || (rx_byte == '\n')) { //Fin de linea
			if ((rx_byte == '\r') || (rx_len > 0)) { //Con \r\n solo se baja de linea una vez
				echo_Push('\r');
				echo_Push('\n');
			}
			if ((rx_len > 0) && (cmd_ready == 0)) { //Si la FSM todavia procesa la anterior, esta se pierde
				memcpy(cmd_buf, rx_line, rx_len);
				cmd_buf[rx_len] = '\0';
				cmd_ready = 1;
			}
			rx_len = 0;
		}
		else if ((rx_byte == 0x08) || (rx_byte == 0x7F)) { //Backspace
			if (rx_len > 0) {
				rx_len--;
				echo_Push('\b'); //Borra la letra en la terminal: atras, espacio, atras
				echo_Push(' ');
				echo_Push('\b');
			}
		}
		else if (rx_len < LINE_MAX) {
			rx_line[rx_len] = (char) rx_byte;
			rx_len++;
			echo_Push((char) rx_byte); //Eco: la tecla vuelve a la terminal
		}
		HAL_UART_Receive_IT(&huart2, &rx_byte, 1); //Siguiente byte
	}
}

//Un error de UART (por ejemplo overrun) detiene la recepcion: se vuelve a arrancar
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
	if (huart->Instance == USART2) {
		HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
	}
}

//El DMA termino y el SPI saco el ultimo bit: la tira ya tiene los colores
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi){
	if (hspi->Instance == SPI1) {
		ws2812_TxDone();
	}
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi){
	if (hspi->Instance == SPI1) {
		ws2812_TxDone(); //Se libera para intentar en la siguiente muestra
	}
}
