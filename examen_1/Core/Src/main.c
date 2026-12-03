/**
 ******************************************************************************
 * @file           : main.c
 * @author         : Valentina Lopera Urrego
 * @brief          : Examen de Taller V. Procesador a 100 MHz, MCO1 configurable,
 *                   OLED 0.96" (I2C), MPU6050 (I2C), tira WS2812B de 4 LEDs
 *                   (SPI + DMA) y reloj (Tiny RTC si esta, si no un reloj por software).
 *                   Librerias HAL, organizado como una Maquina de Estados Finitos
 *                   (FSM) igual que el Taller Joystick ADC UART.
 ******************************************************************************
 *
 *** Mapeo de Pines (Nucleo-F411RE):
 ** MCO1 -> PA8 (D7), AF00: saca HSI, LSE o PLL con preescaler /1 a /5 (para el osciloscopio)
 *
 ** I2C1 - AF04, 400 kHz (modo rapido): pantalla y acelerometro
 * - SCL -> PB6, AF04   SDA -> PB7, AF04
 * - OLED SSD1306 0.96" 128x64 ...... 0x3C
 * - MPU6050 (GY-521) ............... 0x68 (AD0 en GND) o 0x69 (AD0 a 3.3 V): se detecta solo
 * - INT del MPU6050 -> PB5 (EXTI5, flanco de subida): un pulso cada 1 ms (dato listo)
 * - Lectura de la captura por DMA: I2C1_RX = DMA1 stream 0 canal 1
 *
 ** I2C2 - 100 kHz (modo estandar): Tiny RTC, en su propio bus porque el DS1307 no va mas rapido
 * - SCL -> PB10, AF04   SDA -> PB9, AF09 (en esta placa PB3 no esta conectado)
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
 * - TIM3 interrumpe cada 50 ms: lectura "en vivo" del MPU6050 para la pantalla y la tira.
 *
 * - Captura a 1 kHz (comando capturar): el MPU6050 genera un pulso en INT cada 1 ms
 *   (SMPLRT_DIV = 0, DLPF de 184 Hz). Ese pulso entra por PB5 (EXTI5) y en su callback se
 *   arranca la lectura de los 6 bytes por I2C con DMA (~0.2 ms a 400 kHz). Cuando el DMA
 *   termina, HAL_I2C_MemRxCpltCallback guarda la muestra en cap_x, cap_y, cap_z (int16_t,
 *   512 datos cada uno, en cuentas del sensor: 16384 = 1 g). 512 muestras = 512 ms.
 *   Mientras dura la captura, la pantalla y la lectura en vivo no usan el bus I2C1.
 *   Al terminar se calcula la frecuencia de la senal (cruces por el promedio) y
 *   graficar manda las 512 muestras "x,y,z" en m/s2 para verlas en CoolTerm (View > Chart).
 *   Todo lo que se muestra va en m/s2 (SI): 1 g = 9.80665 m/s2. Por dentro se trabaja en mg.
 *
 * - OLED: cada 2 muestras (100 ms) se dibuja un cuadro en un framebuffer de
 *   1024 bytes y se manda una pagina (128 bytes, ~12 ms a 100 kHz) por cada
 *   pasada de la FSM, asi nunca se bloquea 100 ms seguidos.
 *
 * - USART2 a 115200 8N1 con DMA, igual que la etapa 4 de la tarea 3:
 *   Recepcion: dos bloques de 32 bytes (A y B) que se turnan ("ping-pong"). El DMA1 stream 5
 *   llena un bloque hasta que la linea queda en silencio (IDLE) o se llena; el callback se lo
 *   entrega a la FSM (EV_RX_BLOCK) y sigue recibiendo en el otro.
 *   Transmision: uart_Print() solo copia el texto a tx_fill; en cada pasada de la FSM,
 *   uart_Flush() lo pasa a tx_dma_buf y el DMA1 stream 6 lo envia mientras la CPU sigue.
 *
 * - SPI1 a 6.25 MHz (100 MHz / 16, 160 ns por bit): cada bit del WS2812B son 8 bits
 *   de SPI (un byte, 1.28 us): 0 -> 11000000 (alto 320 ns), 1 -> 11111000 (alto 800 ns).
 *   Se envia por DMA2 stream 3 canal 3.
 *
 *
 * ===================== FSM ===================== *
 *
 *   Estado actual     Evento              Estado siguiente   Accion [ENTER]
 *   ----------------  ------------------  -----------------  -----------------------------------
 *   STATE_IDLE        EV_RX_BLOCK         STATE_RX           -
 *   STATE_IDLE        EV_CAPTURE_DONE     STATE_CAPTURE      -
 *   STATE_IDLE        EV_DUMP             STATE_DUMP         -
 *   STATE_IDLE        EV_SAMPLE_TICK      STATE_SAMPLE       -
 *   STATE_IDLE        EV_BLINK_TICK       STATE_BLINK        -
 *   STATE_IDLE        EV_OLED_PAGE        STATE_FLUSH        -
 *   STATE_IDLE        EV_FRAME_TICK       STATE_DRAW         -
 *   STATE_RX          (incondicional)     STATE_IDLE         rx_Process(): eco, lineas y comandos
 *   STATE_CAPTURE     (incondicional)     STATE_IDLE         capture_Report(): frecuencia y resumen
 *   STATE_DUMP        (incondicional)     STATE_IDLE         dump_Step(): unas lineas de las 512
 *   STATE_SAMPLE      (incondicional)     STATE_LEDS         sample_Process()
 *   STATE_LEDS        (incondicional)     STATE_IDLE         leds_Update()
 *   STATE_BLINK       (incondicional)     STATE_IDLE         led_Toggle()
 *   STATE_DRAW        (incondicional)     STATE_IDLE         oled_Draw() (deja 8 paginas pendientes)
 *   STATE_FLUSH       (incondicional)     STATE_IDLE         oled_FlushStep() (una pagina)
 *   STATE_ERROR       (cualquiera)        STATE_IDLE         recuperacion
 *
 * Comandos (CoolTerm 115200 8N1; el eco lo hace la placa, "Local Echo" apagado):
 *   ayuda | info | buscar | pantalla hora|acel|tira
 *   mco | mco fuente hsi|lse|pll | mco divisor 1..5
 *   hora | hora probar | hora 12|24 | fecha dma|mda|amd|texto
 *   acel | capturar | graficar | eje x|y|z|todos | cero | cero quitar
 *   tira eje x|y|z | tira segundos | tira rojo|verde|azul|blanco|arcoiris|apagar | brillo 0..100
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
#define RX_BLOCK_SIZE    32U   //Tamano de cada bloque de recepcion (A y B)
#define TX_BUF_SIZE      1024U //Tamano de los buffers de transmision
#define GRAPH_TOP        11    //Primera fila de la grafica (arriba van los numeros)
#define GRAPH_BOTTOM     63    //Ultima fila de la grafica
#define GRAPH_CENTER     ((GRAPH_TOP + GRAPH_BOTTOM) / 2) //Fila del 0 g
#define GRAPH_HALF       ((GRAPH_BOTTOM - GRAPH_TOP) / 2) //Pixeles de 0 a 2 g
#define LED_MAX_LEVEL    128U  //Brillo maximo de la tira (de 255)
#define CAP_N            512U  //Muestras por eje en cada captura (512 ms a 1 kHz)

//Estados de la FSM (el QUE)
typedef enum {
	STATE_IDLE, //Reposo: espera un evento sin hacer nada mas (no bloquea)
	STATE_RX, //Procesa un bloque recibido por DMA: eco, armado de lineas y comandos
	STATE_CAPTURE, //Termino la captura de 512 muestras: frecuencia y resumen
	STATE_DUMP, //Envia unas lineas mas de "graficar" (sin bloquear)
	STATE_SAMPLE, //Lee el MPU6050 en vivo para la pantalla y la tira (cada 50 ms)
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
	EV_RX_BLOCK, //El DMA de la UART entrego un bloque de bytes
	EV_CAPTURE_DONE, //Llegaron las 512 muestras de la captura a 1 kHz
	EV_DUMP, //Hay lineas de "graficar" por enviar y espacio en el buffer de TX
	EV_SAMPLE_TICK, //Vencio el periodo de muestreo (50 ms)
	EV_BLINK_TICK, //Vencio el periodo del blinky (250 ms)
	EV_OLED_PAGE, //Quedan paginas del cuadro por mandar
	EV_FRAME_TICK //Toca dibujar un cuadro nuevo
} Event_t;

//Modos de la pantalla
typedef enum {
	MODE_CLOCK, //Hora (Tiny RTC o reloj por software)
	MODE_ACCEL, //Grafica del acelerometro
	MODE_LED //Estado de la tira: los 4 LEDs, su color, el modo y el brillo
} Mode_t;

//Que hace la tira
typedef enum {
	LED_AXIS, //Sigue solo el eje elegido con "tira eje x|y|z"
	LED_SECONDS, //Cuenta los segundos del Tiny RTC
	LED_COLOR, //Un color fijo para los 4 LEDs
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
DMA_HandleTypeDef hdma_i2c1_rx; //DMA1 stream 0 canal 1 (lectura del MPU6050 en la captura)
DMA_HandleTypeDef hdma_usart2_rx; //DMA1 stream 5 canal 4
DMA_HandleTypeDef hdma_usart2_tx; //DMA1 stream 6 canal 4

//Variables de la FSM
State_t current_state = STATE_IDLE; //Estado actual, siempre inicia en reposo
uint8_t state_entry_flag = 1; //Vale 1 al llegar a un estado para que su [ENTER] corra una vez

//Banderas que dejan los callbacks (volatile: cambian fuera del flujo normal)
volatile uint8_t sample_flag = 0; //TIM3
volatile uint8_t blink_flag = 0; //TIM4

//Captura a 1 kHz: 512 muestras por eje, en cuentas del sensor (int16_t, como las entrega el MPU6050)
int16_t cap_x[CAP_N];
int16_t cap_y[CAP_N];
int16_t cap_z[CAP_N];
volatile uint16_t cap_index = 0; //Siguiente posicion de los arreglos
volatile uint8_t cap_active = 0; //1 mientras se captura (la pantalla y la lectura en vivo no usan I2C1)
volatile uint8_t cap_done_flag = 0; //1 cuando llegaron las 512 (lo convierte la FSM en EV_CAPTURE_DONE)
volatile uint8_t cap_dma_busy = 0; //1 mientras el DMA lee una muestra
volatile uint16_t cap_missed = 0; //Pulsos de INT que llegaron con el DMA ocupado (muestras perdidas)
uint8_t cap_raw[6]; //XH XL YH YL ZH ZL que deja el DMA
uint8_t cap_valid = 0; //1 si hay una captura completa para "graficar"
uint32_t cap_start_tick = 0; //Para medir cuanto duro la captura
volatile uint32_t cap_t_first = 0; //Ciclos del CPU (DWT->CYCCNT) cuando llego la primera muestra
volatile uint32_t cap_t_last = 0; //Ciclos del CPU cuando llego la ultima muestra
uint16_t dump_index = 0; //Siguiente linea de "graficar"
uint8_t dump_active = 0; //1 mientras se envian las 512 lineas

//Recepcion de la UART por DMA (ping-pong)
uint8_t rx_block[2][RX_BLOCK_SIZE]; //Bloques A (0) y B (1): el DMA escribe aqui
volatile uint16_t rx_size[2] = {0, 0}; //Bytes recibidos en cada bloque
volatile uint8_t rx_ready[2] = {0, 0}; //1: el bloque es de la FSM. 0: es del DMA
volatile uint8_t rx_dma_index = 0; //Bloque que esta llenando el DMA
volatile uint8_t rx_paused = 0; //1: los dos bloques estan ocupados, no hay recepcion
uint8_t rx_read_index = 0; //Bloque que le toca procesar a la FSM
char rx_line[LINE_MAX + 1]; //Linea que se esta escribiendo
uint8_t rx_len = 0; //Caracteres de rx_line
uint8_t rx_prev = 0; //Byte anterior, para tratar \r\n como un solo Enter

//Transmision de la UART por DMA
char tx_fill[TX_BUF_SIZE]; //Aqui se acumula el texto por enviar
uint16_t tx_fill_len = 0; //Cuanto texto hay en tx_fill
uint8_t tx_dma_buf[TX_BUF_SIZE]; //El DMA lee de aqui mientras envia
volatile uint8_t tx_busy = 0; //1 mientras el DMA esta enviando

//Comando "hora probar": se lee el RTC, y 1.5 s despues se vuelve a leer para ver si avanzo
uint8_t rtc_check_pending = 0;
uint32_t rtc_check_tick = 0;
rtc_time_t rtc_check_first;

//Estado de la aplicacion
Mode_t mode = MODE_CLOCK; //Modo de la pantalla
uint8_t graph_axis = 3; //0 = X, 1 = Y, 2 = Z, 3 = los tres
uint32_t mco_source = RCC_MCO1SOURCE_PLLCLK; //Fuente actual del MCO1
uint32_t mco_div = RCC_MCODIV_5; //Preescaler actual del MCO1
const uint32_t mco_div_table[5] = {RCC_MCODIV_1, RCC_MCODIV_2, RCC_MCODIV_3, RCC_MCODIV_4, RCC_MCODIV_5}; //Preescaler 1..5
int16_t zero_off[3] = {0, 0, 0}; //Lo que se le resta a X, Y, Z (mg) despues del comando cero
LedMode_t led_mode = LED_OFF; //Que hace la tira: al arrancar esta apagada hasta que se de un comando
uint8_t led_axis = 0; //Eje de LED_AXIS: 0 = X, 1 = Y, 2 = Z
uint8_t led_rgb[3] = {255, 255, 255}; //Color de LED_COLOR
int16_t bright_pct = 30; //Brillo de la tira en % (comando brillo)
accel_t accel = {0, 0, 0}; //Ultima muestra del MPU6050 en mg
uint8_t accel_ok = 0; //1 si la ultima lectura salio bien
uint8_t date_fmt = 0; //Formato de la fecha: 0 DD/MM/AA, 1 MM/DD/AA, 2 AAAA-MM-DD, 3 DD MES AA (rtc fecha)
uint8_t frame_count = 0; //Muestras desde el ultimo cuadro
uint8_t frame_flag = 0; //Toca dibujar un cuadro
uint8_t pages_left = 0; //Paginas del cuadro que faltan por mandar

//Grafica: ultimas 128 muestras de cada eje en mg
int16_t graph[3][OLED_WIDTH];
uint8_t graph_head = 0; //Donde va la siguiente muestra
uint8_t graph_count = 0; //Cuantas hay (maximo 128)

const char *day_names[8] = {"?", "Lunes", "Martes", "Miercoles", "Jueves", "Viernes", "Sabado", "Domingo"};
const char *month_names[13] = {"???", "ENE", "FEB", "MAR", "ABR", "MAY", "JUN", "JUL", "AGO", "SEP", "OCT", "NOV", "DIC"};
const char *date_fmt_names[4] = {"dma", "mda", "amd", "texto"}; //dia/mes/anio, mes/dia/anio, anio-mes-dia, con el nombre del mes

//Cabecera de funciones

//Drivers de la FSM (el COMO)
Event_t get_next_event(void); //Lee y limpia las banderas y las convierte en UN evento
void sample_Process(void); //MPU6050 en vivo y grafica de la pantalla
void capture_Start(void); //Arranca la captura de 512 muestras a 1 kHz
void capture_Report(void); //Resumen de la captura: duracion, perdidas, frecuencia
void dump_Step(void); //Envia algunas lineas de "graficar"
uint32_t freq_Estimate(const int16_t *v, uint16_t n, uint32_t period_ns); //Frecuencia en centesimas de Hz (cruces por el promedio)
void leds_Update(void); //Colores de la tira segun led_mode
void leds_Bubble(int32_t value, uint8_t axis); //Un LED que se mueve con la inclinacion de un eje
const char *led_ModeName(void); //Nombre del modo de la tira para info y la OLED
void led_Toggle(void); //Cambia el LED de PH1
void oled_Draw(void); //Dibuja el cuadro del modo actual
void command_Execute(char *line); //Interpreta una linea de la terminal
void uart_Print(const char *text); //Agrega un texto a lo que se va a enviar por DMA (no espera)
void uart_Write(const char *data, uint16_t len); //Igual que uart_Print, con longitud
void uart_Flush(void); //Si el DMA de TX esta libre, envia lo que esta esperando
void rx_Start(void); //Arranca el DMA de recepcion en el bloque rx_dma_index
void rx_Process(void); //Procesa un bloque recibido: eco, lineas y comandos
void rx_AddByte(uint8_t c); //Agrega un byte a la linea; con Enter ejecuta el comando
void rtc_CheckFinish(void); //Segunda lectura del comando "hora probar"
bool clock_Get(rtc_time_t *t); //Lee el Tiny RTC; false si no responde
void build_Time(rtc_time_t *t); //Fecha y hora de cuando se compilo main.c (__DATE__ y __TIME__)
void fmt_Time(char *out, size_t size, const rtc_time_t *t); //"14:05:09" o "02:05:09 PM" segun el modo del chip
void fmt_Date(char *out, size_t size, const rtc_time_t *t); //La fecha en el formato elegido con "fecha"
uint32_t time_Key(const rtc_time_t *t); //Fecha y hora en un solo numero, para comparar
uint8_t weekday_Calc(uint8_t day, uint8_t month, uint8_t year); //1 = lunes ... 7 = domingo
void draw_Clock(void); //Pantalla del modo hora
void rtc_Init(void); //Si el Tiny RTC nunca se puso en hora, le escribe la hora de compilacion
void draw_Accel(void); //Pantalla del modo acelerometro
void draw_Leds(void); //Pantalla del modo LED
void draw_Trace(uint8_t axis); //Una linea de la grafica
void format_MS2(char *out, size_t size, int32_t mg, uint8_t decimals); //mg a texto en m/s2: 1000 -> "+9.81"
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
void init_I2C1_DMA(void);
void init_SPI1(void);
void init_MPU_INT(void);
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
	init_MPU_INT(); //PB5 = INT del MPU6050, EXTI por flanco de subida

	uart_Print("\r\n=== Examen Taller V: 100 MHz + MCO1 + OLED + MPU6050 + WS2812B + RTC ===\r\n");
	(void)oled_Init(&hi2c1); //Cada driver guarda el handle del bus y revisa si su dispositivo contesta
	(void)mpu6050_Init(&hi2c1);
	(void)ds1307_Init(&hi2c2); //El Tiny RTC esta en su propio bus
	rtc_Init(); //Solo la primera vez (RTC sin fecha valida): le pone la hora de compilacion
	ws2812_Init(&hspi1);
	command_Execute("info"); //Muestra que se encontro en el bus
	uart_Print("escribe ayuda para ver los comandos\r\n> ");

	rx_Start(); //Empieza a recibir por DMA en el bloque A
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
			uart_Flush(); //Si hay texto esperando y el DMA de TX esta libre, lo envia (no bloquea)
			current_event = get_next_event();

			if (current_event == EV_RX_BLOCK) {
				current_state = STATE_RX;
				state_entry_flag = 1;
			}
			else if (current_event == EV_CAPTURE_DONE) {
				current_state = STATE_CAPTURE;
				state_entry_flag = 1;
			}
			else if (current_event == EV_DUMP) {
				current_state = STATE_DUMP;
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

		case STATE_RX: //El DMA entrego un bloque: eco, armado de la linea y, con Enter, el comando
			if (state_entry_flag) {
				rx_Process();
				state_entry_flag = 0;
			}
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;

		case STATE_CAPTURE: //Llegaron las 512 muestras
			if (state_entry_flag) {
				capture_Report();
				state_entry_flag = 0;
			}
			current_state = STATE_IDLE;
			state_entry_flag = 1;
			break;

		case STATE_DUMP: //Unas lineas mas de "graficar": asi el envio de 512 lineas no detiene la FSM
			if (state_entry_flag) {
				dump_Step();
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

//Convierte las banderas en UN evento. Prioridad: UART > muestreo > blinky > OLED
Event_t get_next_event(void){
	if (rx_ready[rx_read_index] == 1) { //El DMA ya termino el bloque que le toca a la FSM
		return EV_RX_BLOCK;
	}
	if (cap_done_flag == 1) {
		cap_done_flag = 0;
		return EV_CAPTURE_DONE;
	}
	if (dump_active && ((TX_BUF_SIZE - tx_fill_len) > 200)) { //Solo si hay espacio: no se espera al DMA
		return EV_DUMP;
	}
	if (sample_flag == 1) {
		sample_flag = 0;
		return EV_SAMPLE_TICK;
	}
	if (blink_flag == 1) {
		blink_flag = 0;
		return EV_BLINK_TICK;
	}
	if (cap_active) { //Durante la captura el bus I2C1 es solo del DMA: no se dibuja la pantalla
		return EV_NONE;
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
	if (cap_active) { //Durante la captura no se toca el bus I2C1
		return;
	}
	accel_ok = mpu6050_ReadAccel(&accel) ? 1 : 0; //6 bytes por I2C, ~0.2 ms a 400 kHz
	accel.x = (int16_t) (accel.x - zero_off[0]); //Se resta el cero que se fijo con el comando cero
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

	if (rtc_check_pending && ((HAL_GetTick() - rtc_check_tick) >= 1500)) { //Ya pasaron 1.5 s desde "hora probar"
		rtc_CheckFinish();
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
	uint32_t level;

	level = ((uint32_t) bright_pct * LED_MAX_LEVEL) / 100; //Brillo del comando brillo
	ws2812_SetBrightness((uint8_t) level);
	ws2812_Clear();

	if (led_mode == LED_COLOR) { //Todos del mismo color
		for (i = 0; i < WS2812_LED_COUNT; i++) {
			ws2812_SetPixel(i, led_rgb[0], led_rgb[1], led_rgb[2]);
		}
	}
	else if (led_mode == LED_RAINBOW) { //Cada LED corrido 256 / 4 = 64 posiciones en la rueda de colores
		for (i = 0; i < WS2812_LED_COUNT; i++) {
			wheel_Color((uint8_t) ((HAL_GetTick() / 8) + (i * (256U / WS2812_LED_COUNT))), &r, &g, &b);
			ws2812_SetPixel(i, r, g, b);
		}
	}
	else if (led_mode == LED_SECONDS) { //Cada LED son 60 / 4 = 15 segundos del minuto
		if (!clock_Get(&t)) {
			t.seconds = 0; //Sin RTC: solo el primer LED
		}
		pos = (uint8_t) (t.seconds / (60U / WS2812_LED_COUNT)); //0 a 3
		for (i = 0; i < pos; i++) {
			ws2812_SetPixel(i, 0, 40, 255); //Los que ya pasaron en azul
		}
		ws2812_SetPixel(pos, 255, 255, 255); //El actual en blanco
	}
	else if (led_mode == LED_AXIS) { //La tira sigue la inclinacion del eje elegido
		if (!accel_ok) {
			ws2812_SetPixel(0, 255, 0, 0); //Sin MPU: el primer LED en rojo
		}
		else {
			int32_t v[3];
			v[0] = accel.x; v[1] = accel.y; v[2] = accel.z;
			leds_Bubble(v[led_axis], led_axis);
		}
	}
	//LED_OFF: se queda todo en 0
	(void)ws2812_Show(); //Si el envio anterior no termino, sale en la siguiente muestra
}

/* Burbuja de inclinacion: un LED encendido que se mueve con la aceleracion de un eje.
 *   -1 g (-9.8 m/s2) -> primer LED ... +1 g (+9.8 m/s2) -> ultimo LED
 *   Cerca de 0 (menos de 0.15 g) se encienden los dos LEDs del centro: "a nivel".
 * El color dice que eje es: X rojo, Y verde, Z azul */
void leds_Bubble(int32_t value, uint8_t axis){
	const uint8_t axis_rgb[3][3] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}}; //X rojo, Y verde, Z azul
	uint8_t pos;

	if (value > 1000) {
		value = 1000;
	}
	if (value < -1000) {
		value = -1000;
	}
	if (labs(value) < 150) { //A nivel: los dos del centro
		ws2812_SetPixel((uint16_t) (WS2812_LED_COUNT / 2 - 1), axis_rgb[axis][0], axis_rgb[axis][1], axis_rgb[axis][2]);
		ws2812_SetPixel((uint16_t) (WS2812_LED_COUNT / 2), axis_rgb[axis][0], axis_rgb[axis][1], axis_rgb[axis][2]);
		return;
	}
	pos = (uint8_t) (((value + 1000) * (int32_t) (WS2812_LED_COUNT - 1) + 1000) / 2000); //-1000..1000 mg -> 0..3
	ws2812_SetPixel(pos, axis_rgb[axis][0], axis_rgb[axis][1], axis_rgb[axis][2]);
}

//Nombre del modo de la tira, para info y para la pantalla tira
const char *led_ModeName(void){
	static const char *axis_names[3] = {"EJE X", "EJE Y", "EJE Z"};

	switch (led_mode) {
		case LED_AXIS:    return axis_names[led_axis];
		case LED_SECONDS: return "SEGUNDOS";
		case LED_COLOR:   return "COLOR";
		case LED_RAINBOW: return "ARCOIRIS";
		default:          return "APAGADA";
	}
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

//Lee fecha y hora del Tiny RTC. Devuelve false si no responde o si lo leido no es una fecha valida
bool clock_Get(rtc_time_t *t){
	return ds1307_IsPresent() && ds1307_Read(t) && (t->month >= 1) && (t->month <= 12) && (t->day >= 1);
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

/* Pone en hora el Tiny RTC con la hora de compilacion SOLO si:
 *   - nunca se puso en hora (chip nuevo o sin pila: fecha invalida), o
 *   - su hora es ANTERIOR a la compilacion, lo cual es imposible si estuviera bien.
 * Si el RTC esta bien, su hora siempre es posterior a la compilacion, y no se toca: la pila la
 * mantiene. Asi, volver a compilar y flashear lo resincroniza (con unos segundos de diferencia) */
void rtc_Init(void){
	rtc_time_t r;
	rtc_time_t t;

	if (!ds1307_IsPresent()) {
		return;
	}
	build_Time(&t);
	if (!ds1307_Read(&r) || (r.month < 1) || (r.month > 12) || (r.day < 1) || (time_Key(&r) < time_Key(&t))) {
		(void)ds1307_SetDate(t.day, t.month, t.year);
		(void)ds1307_SetTime(t.hours, t.minutes, t.seconds);
	}
}

//Fecha y hora como un solo numero que crece con el tiempo (segundos aproximados desde 2000)
uint32_t time_Key(const rtc_time_t *t){
	return ((((((uint32_t) t->year * 12 + t->month) * 31 + t->day) * 24 + t->hours) * 60 + t->minutes) * 60) + t->seconds;
}

//"14:05:09" en modo 24 h, "02:05:09 PM" en modo 12 h (el modo esta guardado en el DS1307)
void fmt_Time(char *out, size_t size, const rtc_time_t *t){
	uint8_t h12;

	if (ds1307_Is12h()) {
		h12 = (uint8_t) (t->hours % 12);
		if (h12 == 0) {
			h12 = 12; //Las 0 h son las 12 AM y las 12 h son las 12 PM
		}
		snprintf(out, size, "%02u:%02u:%02u %s", h12, t->minutes, t->seconds, (t->hours >= 12) ? "PM" : "AM");
	}
	else {
		snprintf(out, size, "%02u:%02u:%02u", t->hours, t->minutes, t->seconds);
	}
}

//La fecha en el formato de "fecha": 01/12/26, 12/01/26, 2026-12-01 o 01 DIC 26
void fmt_Date(char *out, size_t size, const rtc_time_t *t){
	if (date_fmt == 1) {
		snprintf(out, size, "%02u/%02u/%02u", t->month, t->day, t->year);
	}
	else if (date_fmt == 2) {
		snprintf(out, size, "20%02u-%02u-%02u", t->year, t->month, t->day);
	}
	else if (date_fmt == 3) {
		snprintf(out, size, "%02u %s %02u", t->day, month_names[(t->month <= 12) ? t->month : 0], t->year);
	}
	else {
		snprintf(out, size, "%02u/%02u/%02u", t->day, t->month, t->year);
	}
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

//Modo hora: HH:MM:SS grande, el dia de la semana y la fecha, todo leido del Tiny RTC
void draw_Clock(void){
	rtc_time_t t;
	char text[24];
	int16_t x;

	oled_DrawString(0, 0, "MODO HORA", 1);
	oled_DrawString(110, 0, "RTC", 1);
	oled_DrawHLine(0, 127, 9, 2);

	if (!clock_Get(&t)) { //Sin RTC no se inventa una hora
		oled_DrawString(16, 16, "--:--:--", 2);
		oled_DrawString(4, 40, "Tiny RTC no responde", 1);
		oled_DrawString(10, 52, "I2C2: PB10  PB9", 1);
		return;
	}

	fmt_Time(text, sizeof text, &t);
	text[8] = '\0'; //Solo HH:MM:SS en grande
	oled_DrawString(4, 16, text, 2); //8 letras x 12 px = 96 px
	if (ds1307_Is12h()) {
		oled_DrawString(106, 23, (t.hours >= 12) ? "PM" : "AM", 1); //AM/PM pequeno al lado
	}

	x = (int16_t) ((128 - 6 * strlen(day_names[t.weekday <= 7 ? t.weekday : 0])) / 2); //Centra el nombre del dia
	oled_DrawString(x, 37, day_names[t.weekday <= 7 ? t.weekday : 0], 1);
	fmt_Date(text, sizeof text, &t);
	x = (int16_t) ((128 - 12 * (int16_t) strlen(text)) / 2); //Centrada: cada letra en escala 2 ocupa 12 px
	oled_DrawString(x, 48, text, 2);
}

//Modo acelerometro: valores arriba y grafica que se desplaza abajo
void draw_Accel(void){
	char text[40];
	char gx[10], gy[10], gz[10];
	uint8_t axis;

	if (!accel_ok) {
		oled_DrawString(0, 0, "MODO ACELEROMETRO", 1);
		oled_DrawString(4, 24, "MPU6050 no responde", 1);
		oled_DrawString(4, 36, "AD0 a 3.3V -> 0x69", 1);
		return;
	}
	if (graph_axis == 3) { //Los 3 ejes con un decimal para que quepan: "X+9.8 Y-0.1 Z+9.8"
		format_MS2(gx, sizeof gx, accel.x, 1);
		format_MS2(gy, sizeof gy, accel.y, 1);
		format_MS2(gz, sizeof gz, accel.z, 1);
		snprintf(text, sizeof text, "X%s Y%s Z%s", gx, gy, gz); //Maximo 20 letras = 120 px
	}
	else {
		format_MS2(gx, sizeof gx, graph_axis == 0 ? accel.x : (graph_axis == 1 ? accel.y : accel.z), 2);
		snprintf(text, sizeof text, "EJE %c %s m/s2", 'X' + graph_axis, gx);
	}
	oled_DrawString(0, 0, text, 1);

	oled_DrawHLine(0, 127, GRAPH_CENTER, 4); //0 g punteado
	oled_DrawHLine(0, 3, GRAPH_CENTER - GRAPH_HALF / 2, 1); //Marca de +1 g (+9.8 m/s2)
	oled_DrawHLine(0, 3, GRAPH_CENTER + GRAPH_HALF / 2, 1); //Marca de -1 g (-9.8 m/s2)
	for (axis = 0; axis < 3; axis++) {
		if ((graph_axis == 3) || (graph_axis == axis)) {
			draw_Trace(axis);
		}
	}
	if (graph_axis == 3) { //Con los 3 ejes arriba no cabe la unidad: va abajo a la izquierda, sobre un fondo borrado
		int16_t x, y;
		for (x = 5; x < 31; x++) {
			for (y = GRAPH_BOTTOM - 8; y <= GRAPH_BOTTOM; y++) {
				oled_SetPixel(x, y, false);
			}
		}
		oled_DrawString(6, GRAPH_BOTTOM - 7, "m/s2", 1);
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
 *     [##] [  ] [##] [##]      4 cuadros: lleno = encendido, vacio = apagado
 *      R    -    G    B        color de cada LED
 *   Modo: COLOR
 */
void draw_Leds(void){
	const char color_names[8] = {'-', 'A', 'V', 'C', 'R', 'M', 'Y', 'B'}; //Indice = 4*R + 2*G + B: azul, verde, cian, rojo, magenta, amarillo, blanco
	char text[24];
	uint8_t i;
	uint8_t r, g, b;
	uint8_t code;
	int16_t x0;
	int16_t x;

	oled_DrawString(0, 0, "TIRA LED", 1);
	snprintf(text, sizeof text, "%3d%%", bright_pct);
	oled_DrawString(104, 0, text, 1);
	oled_DrawHLine(0, 127, 9, 2);

	for (i = 0; i < WS2812_LED_COUNT; i++) {
		ws2812_GetPixel(i, &r, &g, &b);
		code = (uint8_t) (((r > 60) ? 4 : 0) + ((g > 60) ? 2 : 0) + ((b > 60) ? 1 : 0)); //Que canales estan prendidos
		x0 = (int16_t) ((128 - (WS2812_LED_COUNT * 24 - 4)) / 2 + i * 24); //Cuadros de 20 px con 4 px de separacion, centrados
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

	snprintf(text, sizeof text, "Modo: %s", led_ModeName());
	oled_DrawString(0, 52, text, 1);
}

/* Arranca la captura: desde el siguiente pulso de INT, cada muestra se lee por DMA y se guarda.
 * La lectura en vivo y la pantalla se pausan para que el bus I2C1 quede solo para la captura */
void capture_Start(void){
	cap_index = 0;
	cap_missed = 0;
	cap_dma_busy = 0;
	cap_valid = 0;
	dump_active = 0;
	pages_left = 0; //Si se estaba enviando un cuadro a la OLED, se abandona
	cap_start_tick = HAL_GetTick();
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; //Habilita el bloque de traza, donde esta el contador DWT
	DWT->CYCCNT = 0; //Contador de ciclos del CPU: 1 ciclo = 10 ns a 100 MHz
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	__HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5); //Que no cuente un pulso viejo
	cap_active = 1; //Desde aqui el callback de EXTI5 lanza lecturas
}

//Resumen de la captura: cuanto duro, cuantas muestras se perdieron y la frecuencia del eje que mas varia
void capture_Report(void){
	char msg[128];
	int32_t min[3] = {32767, 32767, 32767};
	int32_t max[3] = {-32768, -32768, -32768};
	const int16_t *axes[3] = {cap_x, cap_y, cap_z};
	uint16_t i;
	uint8_t a;
	uint8_t main_axis = 0;
	uint32_t f;
	uint32_t period_ns; //Periodo real de muestreo del MPU, medido con el reloj del STM32
	uint32_t span_us; //Tiempo entre la primera y la ultima muestra
	for (a = 0; a < 3; a++) {
		for (i = 0; i < CAP_N; i++) {
			if (axes[a][i] < min[a]) min[a] = axes[a][i];
			if (axes[a][i] > max[a]) max[a] = axes[a][i];
		}
		if ((max[a] - min[a]) > (max[main_axis] - min[main_axis])) {
			main_axis = a; //El eje con mas amplitud es el que vibra
		}
	}
	cap_valid = 1;
	/* El oscilador interno del MPU no da exactamente 1 kHz: se mide el periodo real con el contador
	 * de ciclos del STM32 (DWT->CYCCNT a 100 MHz, con el HSI calibrado de fabrica: error tipico < 1 %).
	 * Entre la primera y la ultima muestra hay 511 periodos */
	span_us = (cap_t_last - cap_t_first) / (SystemCoreClock / 1000000U); //Ciclos a microsegundos
	period_ns = (uint32_t) (((uint64_t) span_us * 1000U) / (CAP_N - 1U));
	snprintf(msg, sizeof msg, "\r\nCaptura lista: %u muestras en %lu ms (perdidas: %u)\r\n",
	         (unsigned) CAP_N, (unsigned long) (span_us / 1000U), (unsigned) cap_missed);
	uart_Print(msg);
	snprintf(msg, sizeof msg, "Periodo real de muestreo: %lu.%03lu ms (fs = %lu.%01lu Hz)\r\n",
	         (unsigned long) (period_ns / 1000000U), (unsigned long) ((period_ns / 1000U) % 1000U),
	         (unsigned long) (10000000000ULL / period_ns / 10U), (unsigned long) ((10000000000ULL / period_ns) % 10U));
	uart_Print(msg);
	{
		char px[10], py[10], pz[10];
		format_MS2(px, sizeof px, (int32_t) ((max[0] - min[0]) * 1000 / MPU6050_LSB_PER_G), 2);
		format_MS2(py, sizeof py, (int32_t) ((max[1] - min[1]) * 1000 / MPU6050_LSB_PER_G), 2);
		format_MS2(pz, sizeof pz, (int32_t) ((max[2] - min[2]) * 1000 / MPU6050_LSB_PER_G), 2);
		snprintf(msg, sizeof msg, "Pico a pico: X=%s  Y=%s  Z=%s m/s2\r\n", px + 1, py + 1, pz + 1); //Sin el signo +
	}
	uart_Print(msg);
	f = freq_Estimate(axes[main_axis], CAP_N, period_ns);
	if (f > 0) {
		snprintf(msg, sizeof msg, "Frecuencia en %c: %lu.%02lu Hz\r\ngraficar: envia las %u muestras a CoolTerm\r\n> ",
		         'X' + main_axis, (unsigned long) (f / 100), (unsigned long) (f % 100), (unsigned) CAP_N);
	}
	else {
		snprintf(msg, sizeof msg, "Frecuencia: no se detecto una senal periodica\r\ngraficar: envia las %u muestras a CoolTerm\r\n> ",
		         (unsigned) CAP_N);
	}
	uart_Print(msg);
}

/* Frecuencia por cruces por el promedio, con histeresis para no contar el ruido como cruces.
 * Se mide el tiempo entre el primer y el ultimo cruce de subida: f = (cruces - 1) / tiempo,
 * con tiempo = (muestras entre los cruces) x (periodo real de muestreo).
 * Devuelve centesimas de Hz (4712 = 47.12 Hz) */
uint32_t freq_Estimate(const int16_t *v, uint16_t n, uint32_t period_ns){
	int32_t mean = 0;
	int32_t min = 32767;
	int32_t max = -32768;
	int32_t hyst;
	uint16_t i;
	uint16_t first = 0;
	uint16_t last = 0;
	uint16_t crossings = 0;
	uint8_t below = 0;

	for (i = 0; i < n; i++) {
		mean += v[i];
		if (v[i] < min) min = v[i];
		if (v[i] > max) max = v[i];
	}
	mean /= n;
	if ((max - min) < 400) { //Menos de ~25 mg (0.24 m/s2) pico a pico: es solo ruido del sensor
		return 0;
	}
	hyst = (max - min) / 3; //Banda de un tercio del pico a pico: el ruido no alcanza a cruzarla
	for (i = 0; i < n; i++) {
		if (v[i] < (mean - hyst / 2)) {
			below = 1; //La senal bajo del todo: el siguiente cruce hacia arriba cuenta
		}
		else if (below && (v[i] > (mean + hyst / 2))) { //Cruce de subida
			below = 0;
			if (crossings == 0) {
				first = i;
			}
			last = i;
			crossings++;
		}
	}
	if ((crossings < 2) || (last == first) || (period_ns == 0)) {
		return 0;
	}
	//f [cHz] = (cruces - 1) x 100 / ((last - first) x periodo [s]) = (cruces - 1) x 1e11 / ((last - first) x periodo [ns])
	return (uint32_t) (((uint64_t) (crossings - 1) * 100000000000ULL) / ((uint64_t) (last - first) * period_ns));
}

/* Envia lineas de "graficar" mientras quepan en el buffer de TX, sin esperar al DMA.
 * Formato "x,y,z" en m/s2 con 2 decimales (solo numeros, puntos y comas): CoolTerm en View > Chart las grafica.
 * El encabezado y el final no tienen comas, asi la grafica los ignora */
void dump_Step(void){
	char line[40];
	char vx[10], vy[10], vz[10];
	int len;

	while (dump_active && ((TX_BUF_SIZE - tx_fill_len) > 40)) {
		format_MS2(vx, sizeof vx, (int32_t) cap_x[dump_index] * 1000 / MPU6050_LSB_PER_G - zero_off[0], 2);
		format_MS2(vy, sizeof vy, (int32_t) cap_y[dump_index] * 1000 / MPU6050_LSB_PER_G - zero_off[1], 2);
		format_MS2(vz, sizeof vz, (int32_t) cap_z[dump_index] * 1000 / MPU6050_LSB_PER_G - zero_off[2], 2);
		len = snprintf(line, sizeof line, "%s,%s,%s\r\n",
		               (vx[0] == '+') ? vx + 1 : vx, (vy[0] == '+') ? vy + 1 : vy, (vz[0] == '+') ? vz + 1 : vz); //Sin "+": solo numeros para la grafica
		uart_Write(line, (uint16_t) len);
		dump_index++;
		if (dump_index >= CAP_N) {
			dump_active = 0;
			uart_Print("fin de graficar (512 muestras)\r\n> ");
		}
	}
}

/* mg a m/s2 (SI): a = mg * 9.80665 / 1000. Se calcula en enteros:
 * centesimas de m/s2 = mg * 980665 / 1000000 (redondeado).
 * 1000 -> "+9.81" (2 decimales) o "+9.8" (1 decimal), -500 -> "-4.90" */
void format_MS2(char *out, size_t size, int32_t mg, uint8_t decimals){
	int64_t cent = ((int64_t) (mg < 0 ? -mg : mg) * 980665 + 500000) / 1000000; //|a| en centesimas de m/s2
	char sign = (mg < 0) ? '-' : '+';

	if (decimals == 1) {
		cent = (cent + 5) / 10; //Decimas de m/s2
		snprintf(out, size, "%c%ld.%01ld", sign, (long) (cent / 10), (long) (cent % 10));
	}
	else {
		snprintf(out, size, "%c%ld.%02ld", sign, (long) (cent / 100), (long) (cent % 100));
	}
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

/* Agrega bytes a tx_fill y vuelve de una: el envio lo hace el DMA en uart_Flush().
 * Un texto mas grande que el buffer (como la ayuda) se copia por pedazos; si un pedazo no
 * cabe, se espera a que el DMA termine lo anterior (maximo 200 ms) */
void uart_Write(const char *data, uint16_t len){
	uint16_t chunk;
	uint32_t start;

	while (len > 0) {
		chunk = (len > TX_BUF_SIZE) ? (uint16_t) TX_BUF_SIZE : len;
		if (chunk > (TX_BUF_SIZE - tx_fill_len)) { //No cabe en lo que queda libre
			start = HAL_GetTick();
			while (tx_busy && ((HAL_GetTick() - start) < 200)) { //Espera a que el DMA termine
			}
			uart_Flush(); //Le pasa al DMA lo que esperaba y deja tx_fill vacio
			if (chunk > (TX_BUF_SIZE - tx_fill_len)) { //El DMA no arranco: se descarta para no quedarse aqui
				return;
			}
		}
		memcpy(&tx_fill[tx_fill_len], data, chunk);
		tx_fill_len = (uint16_t) (tx_fill_len + chunk);
		data += chunk;
		len = (uint16_t) (len - chunk);
	}
}

//Agrega un string a lo que se va a enviar
void uart_Print(const char *text){
	uart_Write(text, (uint16_t) strlen(text));
}

/* Si el DMA de TX esta libre y hay texto esperando, lo copia a tx_dma_buf y arranca el DMA.
 * Asi la FSM puede seguir agregando texto a tx_fill mientras el DMA envia */
void uart_Flush(void){
	if ((tx_busy == 0) && (tx_fill_len > 0)) {
		memcpy(tx_dma_buf, tx_fill, tx_fill_len);
		tx_busy = 1; //Primero esto: el callback puede llegar muy rapido
		if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK) {
			tx_fill_len = 0;
		}
		else {
			tx_busy = 0; //No arranco: se intenta en la siguiente pasada
		}
	}
}

//Arranca la recepcion por DMA en el bloque rx_dma_index: termina con la linea IDLE o al llenarse
void rx_Start(void){
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index], RX_BLOCK_SIZE) == HAL_OK) {
		__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT); //Sin interrupcion de medio buffer
	}
}

/* Procesa el bloque que le toca a la FSM, lo devuelve al DMA y, si la recepcion estaba en
 * pausa (los dos bloques ocupados), la vuelve a arrancar en este bloque */
void rx_Process(void){
	uint16_t i;
	uint8_t restart = 0;

	for (i = 0; i < rx_size[rx_read_index]; i++) {
		rx_AddByte(rx_block[rx_read_index][i]); //Eco, linea y comando
	}

	__disable_irq(); //Que el callback no se meta mientras se cambian las banderas
	rx_ready[rx_read_index] = 0; //El bloque vuelve a ser del DMA
	if (rx_paused) {
		rx_paused = 0;
		rx_dma_index = rx_read_index;
		restart = 1;
	}
	__enable_irq();

	if (restart) {
		rx_Start();
	}
	rx_read_index = (uint8_t) (1 - rx_read_index); //Los bloques se usan por turnos: A, B, A...
}

//Un byte de la terminal: eco, Backspace, y con Enter se ejecuta el comando (igual que la tarea 3)
void rx_AddByte(uint8_t c){
	if ((c == '\n') && (rx_prev == '\r')) { //El \n de un \r\n: el Enter ya se atendio
		rx_prev = c;
		return;
	}
	rx_prev = c;

	if ((c == '\r') || (c == '\n')) { //Enter
		uart_Print("\r\n");
		if (rx_len > 0) {
			rx_line[rx_len] = '\0'; //Ahora es un string de C
			command_Execute(rx_line);
		}
		rx_len = 0;
		uart_Print("> ");
	}
	else if ((c == 0x08) || (c == 0x7F)) { //Backspace
		if (rx_len > 0) {
			rx_len--;
			uart_Print("\b \b"); //Borra la letra en la terminal
		}
	}
	else if (rx_len < LINE_MAX) {
		rx_line[rx_len] = (char) c;
		rx_len++;
		uart_Write((const char *) &c, 1); //Eco
	}
}

//Segunda parte de "hora probar": 1.5 s despues, el RTC tiene que haber avanzado al menos 1 segundo
void rtc_CheckFinish(void){
	char msg[96];
	rtc_time_t t;

	rtc_check_pending = 0;
	if (!clock_Get(&t)) {
		uart_Print("\r\nhora probar: el Tiny RTC dejo de responder\r\n> ");
		return;
	}
	if ((t.seconds != rtc_check_first.seconds) || (t.minutes != rtc_check_first.minutes)) {
		snprintf(msg, sizeof msg, "\r\nhora probar: OK, el oscilador corre (%02u:%02u:%02u -> %02u:%02u:%02u)\r\n> ",
		         rtc_check_first.hours, rtc_check_first.minutes, rtc_check_first.seconds, t.hours, t.minutes, t.seconds);
	}
	else {
		snprintf(msg, sizeof msg, "\r\nhora probar: ERROR, la hora no avanzo (%02u:%02u:%02u): oscilador detenido\r\n> ",
		         t.hours, t.minutes, t.seconds);
	}
	uart_Print(msg);
}

//Interpreta una linea de la terminal. Cada comando responde con una linea
void command_Execute(char *line){
	char msg[128];
	char word[12] = "";
	char arg[16] = "";
	char arg2[12] = "";
	unsigned h;
	int n;
	uint8_t addr;

	n = sscanf(line, "%11s %15s %11s", word, arg, arg2); //Comando y hasta dos argumentos

	if (strcmp(word, "ayuda") == 0) {
		uart_Print("Comandos:\r\n"
		           " General\r\n"
		           "  info                 estado de los relojes y de los modulos\r\n"
		           "  buscar               direcciones que contestan en I2C1 y en I2C2\r\n"
		           "  pantalla hora        OLED con la hora y la fecha\r\n"
		           "  pantalla acel        OLED con la grafica del acelerometro\r\n"
		           "  pantalla tira        OLED con el estado de la tira\r\n"
		           " Reloj de salida MCO1 (PA8)\r\n"
		           "  mco                  fuente y divisor actuales\r\n"
		           "  mco fuente hsi|lse|pll   senal que sale por PA8\r\n"
		           "  mco divisor 1..5     divide la senal de PA8\r\n"
		           " Tiny RTC (DS1307)\r\n"
		           "  hora                 lee la fecha y la hora\r\n"
		           "  hora probar          verifica que el reloj avanza\r\n"
		           "  hora 12|24           formato de 12 h (AM/PM) o 24 h\r\n"
		           "  fecha dma|mda|amd|texto   formato de la fecha\r\n");
		uart_Print(" Acelerometro (MPU6050, en m/s2)\r\n"
		           "  acel                 lee X Y Z una vez\r\n"
		           "  capturar             512 muestras por eje a 1 kHz\r\n"
		           "  graficar             envia la captura (CoolTerm: View > Chart)\r\n"
		           "  eje x|y|z|todos      eje que se grafica en la OLED\r\n"
		           "  cero                 la posicion actual queda como 0\r\n"
		           "  cero quitar          vuelve a las medidas reales\r\n"
		           " Tira LED\r\n"
		           "  tira eje x|y|z       un LED se mueve al inclinar ese eje (X rojo, Y verde, Z azul)\r\n"
		           "  tira segundos        cuenta los segundos del Tiny RTC\r\n"
		           "  tira rojo|verde|azul|blanco|arcoiris|apagar\r\n"
		           "  brillo 0..100        brillo de la tira en %\r\n");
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
			snprintf(msg, sizeof msg, "MPU6050  (0x68/0x69): no responde (I2C1: PB6 PB7)\r\n");
		}
		uart_Print(msg);
		snprintf(msg, sizeof msg, "Tiny RTC (0x68): %s\r\n", ds1307_IsPresent() ? "conectado (I2C2)" : "no responde (I2C2: PB10 PB9)");
		uart_Print(msg);
		{
			rtc_time_t t;
			if (clock_Get(&t)) {
				char ft[16], fd[16];
				fmt_Time(ft, sizeof ft, &t);
				fmt_Date(fd, sizeof fd, &t);
				snprintf(msg, sizeof msg, "Fecha y hora: %s %s %s (hora %s - fecha %s)\r\n", day_names[t.weekday <= 7 ? t.weekday : 0],
				         fd, ft, ds1307_Is12h() ? "12" : "24", date_fmt_names[date_fmt]);
				uart_Print(msg);
			}
		}
		snprintf(msg, sizeof msg, "Pantalla: %s   Tira: %s   Captura: %s   Cero: %s\r\n",
		         mode == MODE_CLOCK ? "hora" : (mode == MODE_ACCEL ? "acel" : "tira"), led_ModeName(),
		         cap_valid ? "lista (512)" : "no hay", (zero_off[0] || zero_off[1] || zero_off[2]) ? "fijado" : "real");
		uart_Print(msg);
	}
	else if (strcmp(word, "capturar") == 0) { //Sensor 1: captura de 512 muestras a 1 kHz
		if (!mpu6050_IsPresent()) {
			uart_Print("error: MPU6050 no responde\r\n");
		}
		else if (cap_active || dump_active) {
			uart_Print("error: ya hay una captura o un envio en curso\r\n");
		}
		else {
			uart_Print("capturando 512 muestras a 1 kHz (INT del MPU6050 en PB5)...\r\n");
			capture_Start();
		}
	}
	else if (strcmp(word, "graficar") == 0) { //Sensor 2: envia las 512 muestras para la grafica de CoolTerm
		if (!cap_valid) {
			uart_Print("error: primero usa capturar\r\n");
		}
		else if (cap_active || dump_active) {
			uart_Print("error: ya hay una captura o un envio en curso\r\n");
		}
		else {
			uart_Print("graficar: 512 muestras X Y Z en m/s2 (CoolTerm: View > Chart)\r\n");
			dump_index = 0;
			dump_active = 1; //Las lineas las va enviando STATE_DUMP
		}
	}
	else if (cap_active && ((strcmp(word, "acel") == 0) || (strcmp(word, "cero") == 0) || (strcmp(word, "buscar") == 0))) {
		uart_Print("error: captura en curso\r\n"); //Estos usan el bus I2C1, que esta ocupado con la captura
	}
	else if (strcmp(word, "acel") == 0) { //Lectura unica del MPU6050, sirve para probarlo sin la OLED
		accel_t a;
		char gx[10], gy[10], gz[10];

		if (!mpu6050_IsPresent()) { //Si se conecto despues del reset, se intenta otra vez
			(void)mpu6050_Init(&hi2c1);
		}
		if (mpu6050_ReadAccel(&a)) {
			a.x = (int16_t) (a.x - zero_off[0]); //Con el cero del comando cero
			a.y = (int16_t) (a.y - zero_off[1]);
			a.z = (int16_t) (a.z - zero_off[2]);
			format_MS2(gx, sizeof gx, a.x, 2);
			format_MS2(gy, sizeof gy, a.y, 2);
			format_MS2(gz, sizeof gz, a.z, 2);
			snprintf(msg, sizeof msg, "X=%s  Y=%s  Z=%s m/s2\r\n", gx, gy, gz);
			uart_Print(msg);
		}
		else {
			uart_Print("MPU6050 no responde en 0x68 ni en 0x69: revisa VCC - GND - SDA (PB7) - SCL (PB6)\r\n");
		}
	}
	else if (strcmp(word, "buscar") == 0) { //Pregunta en las 127 direcciones de cada bus quien contesta ACK
		uart_Print("I2C1 (PB6 PB7, 400 kHz):");
		for (addr = 1; addr < 128; addr++) {
			if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t) (addr << 1), 1, 5) == HAL_OK) {
				snprintf(msg, sizeof msg, " 0x%02X", addr);
				uart_Print(msg);
			}
		}
		uart_Print("\r\nI2C2 (PB10 PB9, 100 kHz):");
		for (addr = 1; addr < 128; addr++) {
			if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t) (addr << 1), 1, 5) == HAL_OK) {
				snprintf(msg, sizeof msg, " 0x%02X", addr);
				uart_Print(msg);
			}
		}
		uart_Print("\r\n");
	}
	else if (strcmp(word, "pantalla") == 0) {
		if (strcmp(arg, "hora") == 0) {
			mode = MODE_CLOCK;
		}
		else if (strcmp(arg, "acel") == 0) {
			mode = MODE_ACCEL;
			graph_count = 0; //Grafica limpia
		}
		else if (strcmp(arg, "tira") == 0) {
			mode = MODE_LED;
		}
		else {
			uart_Print("uso: pantalla hora|acel|tira\r\n");
			return;
		}
		snprintf(msg, sizeof msg, "ok: pantalla %s\r\n", arg);
		uart_Print(msg);
	}
	else if ((strcmp(word, "hora") == 0) && (n == 1)) { //RTC 1: lee la fecha y la hora del Tiny RTC
		rtc_time_t t;

		if (clock_Get(&t)) {
			char ft[16], fd[16];
			fmt_Time(ft, sizeof ft, &t);
			fmt_Date(fd, sizeof fd, &t);
			snprintf(msg, sizeof msg, "Tiny RTC: %s %s %s\r\n", day_names[t.weekday <= 7 ? t.weekday : 0], fd, ft);
			uart_Print(msg);
		}
		else {
			uart_Print("error: el Tiny RTC no responde (I2C2: PB10 PB9)\r\n");
		}
	}
	else if ((strcmp(word, "hora") == 0) && (strcmp(arg, "probar") == 0)) { //RTC 2: verifica que el oscilador del DS1307 corre
		if (!clock_Get(&rtc_check_first)) {
			uart_Print("error: el Tiny RTC no responde (I2C2: PB10 PB9)\r\n");
		}
		else { //No se espera aqui: la segunda lectura la hace sample_Process() 1.5 s despues
			rtc_check_pending = 1;
			rtc_check_tick = HAL_GetTick();
			uart_Print("hora probar: leyendo otra vez en 1.5 s...\r\n");
		}
	}
	else if ((strcmp(word, "hora") == 0) && ((strcmp(arg, "12") == 0) || (strcmp(arg, "24") == 0))) { //RTC 3: formato de la hora
		/* Se configura en el propio DS1307: bit 6 del registro 0x02 (1 = 12 h con AM/PM, 0 = 24 h).
		 * La hora no cambia, solo la forma en que el chip la guarda */
		if (ds1307_IsPresent() && ds1307_SetMode12(strcmp(arg, "12") == 0)) {
			snprintf(msg, sizeof msg, "ok: el Tiny RTC quedo en formato de %s horas\r\n", arg);
			uart_Print(msg);
		}
		else {
			uart_Print("error: el Tiny RTC no responde (I2C2: PB10 PB9)\r\n");
		}
	}
	else if ((strcmp(word, "hora") == 0)) {
		uart_Print("uso: hora | hora probar | hora 12|24\r\n");
	}
	else if (strcmp(word, "fecha") == 0) { //RTC 4: formato de la fecha
		uint8_t i;
		uint8_t found = 0;

		for (i = 0; i < 4; i++) {
			if (strcmp(arg, date_fmt_names[i]) == 0) {
				date_fmt = i;
				found = 1;
			}
		}
		if (found) {
			snprintf(msg, sizeof msg, "ok: formato de fecha = %s\r\n", date_fmt_names[date_fmt]);
			uart_Print(msg);
		}
		else {
			uart_Print("uso: fecha dma|mda|amd|texto  (dia/mes/anio, mes/dia/anio, anio-mes-dia, con nombre del mes)\r\n");
		}
	}
	else if ((strcmp(word, "eje") == 0) && (n == 2)) { //Eje de la grafica de la OLED
		if (strcmp(arg, "x") == 0) graph_axis = 0;
		else if (strcmp(arg, "y") == 0) graph_axis = 1;
		else if (strcmp(arg, "z") == 0) graph_axis = 2;
		else if (strcmp(arg, "todos") == 0) graph_axis = 3;
		else { uart_Print("uso: eje x|y|z|todos\r\n"); return; }
		snprintf(msg, sizeof msg, "ok: la OLED grafica %s\r\n", graph_axis == 3 ? "los 3 ejes" : arg);
		uart_Print(msg);
	}
	else if (strcmp(word, "cero") == 0) { //cero: la posicion actual pasa a ser X=0, Y=0, Z=0. cero quitar: medidas reales
		accel_t a;
		int32_t sum[3] = {0, 0, 0};
		uint8_t i;

		if ((n == 2) && (strcmp(arg, "quitar") == 0)) {
			zero_off[0] = 0; zero_off[1] = 0; zero_off[2] = 0;
			graph_count = 0;
			uart_Print("ok: medidas reales (Z = +9.81 m/s2 en reposo)\r\n");
			return;
		}
		for (i = 0; i < 16; i++) { //Promedio de 16 lecturas para que el cero no quede con ruido
			if (!mpu6050_ReadAccel(&a)) {
				uart_Print("error: MPU6050 no responde\r\n");
				return;
			}
			sum[0] += a.x; sum[1] += a.y; sum[2] += a.z;
			HAL_Delay(10); //El MPU da una muestra nueva cada 10 ms (160 ms en total, solo al pedir cero)
		}
		zero_off[0] = (int16_t) (sum[0] / 16);
		zero_off[1] = (int16_t) (sum[1] / 16);
		zero_off[2] = (int16_t) (sum[2] / 16);
		graph_count = 0; //Grafica limpia desde el nuevo cero
		{
			char ox[10], oy[10], oz[10];
			format_MS2(ox, sizeof ox, zero_off[0], 2);
			format_MS2(oy, sizeof oy, zero_off[1], 2);
			format_MS2(oz, sizeof oz, zero_off[2], 2);
			snprintf(msg, sizeof msg, "ok: cero fijado (se resta X=%s Y=%s Z=%s m/s2)\r\n", ox, oy, oz);
		}
		uart_Print(msg);
	}
	else if ((strcmp(word, "tira") == 0) && (strcmp(arg, "eje") == 0)) { //Salida 2: la tira sigue la inclinacion de un eje
		if (strcmp(arg2, "x") == 0) led_axis = 0;
		else if (strcmp(arg2, "y") == 0) led_axis = 1;
		else if (strcmp(arg2, "z") == 0) led_axis = 2;
		else { uart_Print("uso: tira eje x|y|z\r\n"); return; }
		led_mode = LED_AXIS;
		snprintf(msg, sizeof msg, "ok: la tira sigue el eje %c (%s)\r\n", 'X' + led_axis, led_axis == 0 ? "rojo" : (led_axis == 1 ? "verde" : "azul"));
		uart_Print(msg);
	}
	else if ((strcmp(word, "tira") == 0) && (n == 2)) { //Salida 1: colores y modos de la tira
		if (strcmp(arg, "segundos") == 0) led_mode = LED_SECONDS;
		else if (strcmp(arg, "apagar") == 0) led_mode = LED_OFF;
		else if (strcmp(arg, "arcoiris") == 0) led_mode = LED_RAINBOW;
		else if (strcmp(arg, "rojo") == 0) { led_mode = LED_COLOR; led_rgb[0] = 255; led_rgb[1] = 0; led_rgb[2] = 0; }
		else if (strcmp(arg, "verde") == 0) { led_mode = LED_COLOR; led_rgb[0] = 0; led_rgb[1] = 255; led_rgb[2] = 0; }
		else if (strcmp(arg, "azul") == 0) { led_mode = LED_COLOR; led_rgb[0] = 0; led_rgb[1] = 0; led_rgb[2] = 255; }
		else if (strcmp(arg, "blanco") == 0) { led_mode = LED_COLOR; led_rgb[0] = 255; led_rgb[1] = 255; led_rgb[2] = 255; }
		else { uart_Print("uso: tira eje x|y|z | tira segundos | tira rojo|verde|azul|blanco|arcoiris|apagar\r\n"); return; }
		snprintf(msg, sizeof msg, "ok: tira %s\r\n", arg);
		uart_Print(msg);
	}
	else if (strcmp(word, "tira") == 0) {
		uart_Print("uso: tira eje x|y|z | tira segundos | tira rojo|verde|azul|blanco|arcoiris|apagar\r\n");
	}
	else if ((strcmp(word, "brillo") == 0) && (n == 2)) {
		if ((sscanf(arg, "%u", &h) == 1) && (h <= 100)) {
			bright_pct = (int16_t) h;
			snprintf(msg, sizeof msg, "ok: brillo %u %%\r\n", h);
			uart_Print(msg);
		}
		else {
			uart_Print("uso: brillo 0..100\r\n");
		}
	}
	else if (strcmp(word, "mco") == 0) { //mco | mco fuente hsi|lse|pll | mco divisor 1..5
		if (n == 1) { //Solo "mco": muestra la configuracion actual
			mco_Print();
		}
		else if ((strcmp(arg, "fuente") == 0) && (strcmp(arg2, "hsi") == 0)) {
			mco_Set(RCC_MCO1SOURCE_HSI, mco_div);
			mco_Print();
		}
		else if ((strcmp(arg, "fuente") == 0) && (strcmp(arg2, "lse") == 0)) {
			if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) == RESET) { //El cristal de 32.768 kHz no arranco
				uart_Print("error: el LSE no esta corriendo (revisa el cristal X2 de la Nucleo)\r\n");
			}
			else {
				mco_Set(RCC_MCO1SOURCE_LSE, mco_div);
				mco_Print();
			}
		}
		else if ((strcmp(arg, "fuente") == 0) && (strcmp(arg2, "pll") == 0)) {
			mco_Set(RCC_MCO1SOURCE_PLLCLK, mco_div);
			mco_Print();
		}
		else if ((strcmp(arg, "divisor") == 0) && (sscanf(arg2, "%u", &h) == 1) && (h >= 1) && (h <= 5)) {
			mco_Set(mco_source, mco_div_table[h - 1]);
			mco_Print();
		}
		else {
			uart_Print("uso: mco | mco fuente hsi|lse|pll | mco divisor 1..5\r\n");
		}
	}
	else if (n > 0) {
		uart_Print("error: comando desconocido o mal escrito (escribe ayuda)\r\n");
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

	__HAL_RCC_DMA1_CLK_ENABLE(); //USART2 esta en el DMA1

	/* DMA de recepcion: DMA1 stream 5 canal 4 = USART2_RX (tabla de peticiones del DMA1, RM0383) */
	hdma_usart2_rx.Instance = DMA1_Stream5;
	hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4;
	hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY; //Del registro DR de la UART a memoria
	hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE; //Siempre el mismo DR
	hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE; //Avanza en el bloque
	hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
	hdma_usart2_rx.Init.Mode = DMA_NORMAL; //Se detiene al llenarse; el callback arranca el otro bloque
	hdma_usart2_rx.Init.Priority = DMA_PRIORITY_HIGH;
	hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {
		Error_Handler();
	}
	__HAL_LINKDMA(&huart2, hdmarx, hdma_usart2_rx); //El handle de la UART conoce su DMA de RX

	/* DMA de transmision: DMA1 stream 6 canal 4 = USART2_TX */
	hdma_usart2_tx.Instance = DMA1_Stream6;
	hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4;
	hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH; //De memoria al DR de la UART
	hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
	hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;
	hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
	hdma_usart2_tx.Init.Mode = DMA_NORMAL;
	hdma_usart2_tx.Init.Priority = DMA_PRIORITY_LOW;
	hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) {
		Error_Handler();
	}
	__HAL_LINKDMA(&huart2, hdmatx, hdma_usart2_tx);

	HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
	HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0); //La linea IDLE y los errores llegan por la interrupcion de USART2
	HAL_NVIC_EnableIRQ(USART2_IRQn);
}

//I2C1 en PB6 (SCL) y PB7 (SDA), AF04, 400 kHz: pantalla y acelerometro
void init_I2C1(void){
	GPIO_InitTypeDef gpio = {0};

	i2c_BusRecovery(GPIOB, GPIO_PIN_6, GPIO_PIN_7); //Por si un esclavo quedo sosteniendo SDA despues de un reset

	gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7; //PB6 = SCL, PB7 = SDA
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
	init_I2C1_DMA();
}

/* DMA para leer el MPU6050 durante la captura: I2C1_RX = DMA1 stream 0 canal 1.
 * Ademas, la lectura por DMA usa las interrupciones de eventos y errores de I2C1 para la fase
 * de direccion (START, direccion, registro, START repetido) */
void init_I2C1_DMA(void){
	__HAL_RCC_DMA1_CLK_ENABLE();

	hdma_i2c1_rx.Instance = DMA1_Stream0;
	hdma_i2c1_rx.Init.Channel = DMA_CHANNEL_1;
	hdma_i2c1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY; //Del registro DR de I2C1 a cap_raw
	hdma_i2c1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
	hdma_i2c1_rx.Init.MemInc = DMA_MINC_ENABLE;
	hdma_i2c1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_i2c1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
	hdma_i2c1_rx.Init.Mode = DMA_NORMAL; //6 bytes y se detiene
	hdma_i2c1_rx.Init.Priority = DMA_PRIORITY_VERY_HIGH; //La captura no puede esperar
	hdma_i2c1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_i2c1_rx) != HAL_OK) {
		Error_Handler();
	}
	__HAL_LINKDMA(&hi2c1, hdmarx, hdma_i2c1_rx);

	HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);
	HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
	HAL_NVIC_SetPriority(I2C1_EV_IRQn, 1, 0);
	HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
	HAL_NVIC_SetPriority(I2C1_ER_IRQn, 1, 0);
	HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
}

//PB5 = INT del MPU6050. EXTI5 por flanco de subida: un pulso de 50 us cada 1 ms
void init_MPU_INT(void){
	GPIO_InitTypeDef gpio = {0};

	gpio.Pin = GPIO_PIN_5;
	gpio.Mode = GPIO_MODE_IT_RISING; //Interrupcion en el flanco de subida
	gpio.Pull = GPIO_PULLDOWN; //En bajo si el cable de INT no esta conectado
	HAL_GPIO_Init(GPIOB, &gpio);

	HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0); //EXTI5 comparte vector con EXTI6..9
	HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

/* I2C2 en PB10 (SCL, AF04) y PB9 (SDA, AF09), 100 kHz: solo el Tiny RTC.
 * Va aparte porque el DS1307 no funciona por encima de 100 kHz, y asi el acelerometro
 * puede usar I2C1 a 400 kHz. El SDA de I2C2 solo puede ir en PB3 o PB9; en esta placa PB3 no
 * esta conectado, por eso I2C1 se paso a PB6/PB7. PB10 y PB9 toleran 5 V (pull-ups del modulo a 5 V) */
void init_I2C2(void){
	GPIO_InitTypeDef gpio = {0};

	i2c_BusRecovery(GPIOB, GPIO_PIN_10, GPIO_PIN_9);

	gpio.Pin = GPIO_PIN_10; //SCL
	gpio.Mode = GPIO_MODE_AF_OD;
	gpio.Pull = GPIO_PULLUP;
	gpio.Speed = GPIO_SPEED_FREQ_HIGH;
	gpio.Alternate = GPIO_AF4_I2C2; //PB10 = I2C2_SCL en AF04
	HAL_GPIO_Init(GPIOB, &gpio);
	gpio.Pin = GPIO_PIN_9; //SDA
	gpio.Alternate = GPIO_AF9_I2C2; //PB9 = I2C2_SDA en AF09 (en AF04 seria I2C1_SDA)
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

/* Pulso en INT del MPU6050 (cada 1 ms): si hay captura, arranca la lectura por DMA de la muestra.
 * Si el DMA anterior no termino, la muestra se cuenta como perdida */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if ((GPIO_Pin == GPIO_PIN_5) && cap_active) {
		if (cap_dma_busy) {
			cap_missed++;
		}
		else {
			cap_dma_busy = 1;
			if (!mpu6050_ReadRawDMA(cap_raw)) {
				cap_dma_busy = 0; //No arranco (bus ocupado): se pierde esta muestra
				cap_missed++;
			}
		}
	}
}

//El DMA trajo los 6 bytes: se guardan en los arreglos (cada eje: byte alto y byte bajo)
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c){
	if ((hi2c->Instance == I2C1) && cap_active) {
		if (cap_index == 0) {
			cap_t_first = DWT->CYCCNT; //Momento de la primera muestra
		}
		cap_t_last = DWT->CYCCNT; //Momento de la ultima (se sobrescribe hasta la 512)
		cap_x[cap_index] = (int16_t) (((uint16_t) cap_raw[0] << 8) | cap_raw[1]);
		cap_y[cap_index] = (int16_t) (((uint16_t) cap_raw[2] << 8) | cap_raw[3]);
		cap_z[cap_index] = (int16_t) (((uint16_t) cap_raw[4] << 8) | cap_raw[5]);
		cap_index++;
		if (cap_index >= CAP_N) {
			cap_active = 0; //Listas las 512: el bus I2C1 vuelve a ser de la pantalla
			cap_done_flag = 1; //La FSM lo convierte en EV_CAPTURE_DONE
		}
	}
	cap_dma_busy = 0;
}

//Error de I2C1 durante la captura: la muestra se pierde y se sigue con la siguiente
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c){
	if (hi2c->Instance == I2C1) {
		cap_dma_busy = 0;
		cap_missed++;
	}
}

/* El DMA de RX termino un bloque (linea IDLE o bloque lleno): se le entrega a la FSM y se sigue
 * recibiendo en el otro bloque si esta libre; si no, la recepcion queda en pausa */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size){
	uint8_t filled;
	uint8_t other;

	if ((huart->Instance == USART2) && (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT)) {
		filled = rx_dma_index;
		other = (uint8_t) (1 - filled);
		rx_size[filled] = Size;
		rx_ready[filled] = 1; //Desde ahora el bloque es de la FSM (EV_RX_BLOCK)
		if (rx_ready[other] == 0) {
			rx_dma_index = other;
			rx_Start();
		}
		else {
			rx_paused = 1; //rx_Process() la vuelve a arrancar al liberar un bloque
		}
	}
}

//El DMA de TX y la UART terminaron de enviar: se puede enviar lo siguiente
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
	if (huart->Instance == USART2) {
		tx_busy = 0;
	}
}

//Un error de UART (por ejemplo overrun) detiene la recepcion: se vuelve a arrancar
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
	if (huart->Instance == USART2) {
		if (huart->gState == HAL_UART_STATE_READY) { //Un error de TX tambien termina el envio
			tx_busy = 0;
		}
		if (rx_paused == 0) {
			rx_Start();
		}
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
