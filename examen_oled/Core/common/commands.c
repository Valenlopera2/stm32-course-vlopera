/*
 * commands.c
 * Que hace cada comando del examen; sin codigo de UART en este archivo.
 *
 *   help                lista los comandos
 *   info                modo, dispositivos encontrados, stream, ADC
 *   mode [clock|accel]  cambia el modo (sin argumento alterna)
 *   time HH:MM:SS       pone la hora del Tiny RTC
 *   date DD/MM/AA       pone la fecha (tambien acepta DD/MM/AAAA)
 *   stream on|off       manda muestras al PC para graficar
 *   axis x|y|z|all      eje que se grafica en la OLED
 *   leds auto|0..100    brillo de la tira (auto = potenciometro)
 *   blink <ms>          periodo del heartbeat (50 a 5000 ms)
 *
 * Autor: Valentina Lopera Urrego
 */

#include <stdio.h>         //para armar textos, snprintf escribe un texto dentro de una variable
#include <stdlib.h>        //para pasar un texto a numero con strtol
#include <string.h>        //para comparar textos con strcmp
#include "stm32f4xx_hal.h" //HAL_GetTick para el uptime
#include "commands.h"      //para ejecutar el comando escrito (commands_Execute)
#include "app.h"           //el estado de la app: modo, stream, eje, LEDs
#include "heartbeat.h"     //para cambiar y leer el periodo del LED
#include "ds1307.h"        //para poner la hora y la fecha
#include "mpu6050.h"       //para saber si el acelerometro esta
#include "oled.h"          //para saber si la pantalla esta
#include "adc1.h"          //para pasar el ADC a mV

static void cmd_Info(char *reply, size_t size);                         //Prototipo: comando info
static void cmd_Mode(const cmd_t *cmd, char *reply, size_t size);       //Prototipo: comando mode
static void cmd_Time(const cmd_t *cmd, char *reply, size_t size);       //Prototipo: comando time
static void cmd_Date(const cmd_t *cmd, char *reply, size_t size);       //Prototipo: comando date
static void cmd_Stream(const cmd_t *cmd, char *reply, size_t size);     //Prototipo: comando stream
static void cmd_Axis(const cmd_t *cmd, char *reply, size_t size);       //Prototipo: comando axis
static void cmd_Leds(const cmd_t *cmd, char *reply, size_t size);       //Prototipo: comando leds
static void cmd_Blink(const cmd_t *cmd, char *reply, size_t size);      //Prototipo: comando blink
static bool cmd_ParseNumber(const char *text, long *value);             //Prototipo: texto a numero entero
static bool cmd_ParseTriplet(const char *text, char sep, long out[3]);  //Prototipo: "aa:bb:cc" a tres numeros

/* Ejecuta un comando ya analizado y escribe la respuesta en reply (una linea) */
void commands_Execute(const cmd_t *cmd, char *reply, size_t size)
{
	if (cmd->too_many_args) //Llegaron demasiados argumentos?
	{
		(void)snprintf(reply, size, "error: too many arguments"); //Avisa
		return;                                                   //Sale de la funcion
	}

	switch (cmd->id) //Se decide que comando es
	{
	case CMD_HELP: //help
		(void)snprintf(reply, size, "commands: info, mode [clock|accel], time HH:MM:SS, date DD/MM/YY, "
		                            "stream on|off, axis x|y|z|all, leds auto|0..100, blink <ms>");
		break;
	case CMD_INFO:   cmd_Info(reply, size);         break; //info
	case CMD_MODE:   cmd_Mode(cmd, reply, size);    break; //mode
	case CMD_TIME:   cmd_Time(cmd, reply, size);    break; //time
	case CMD_DATE:   cmd_Date(cmd, reply, size);    break; //date
	case CMD_STREAM: cmd_Stream(cmd, reply, size);  break; //stream
	case CMD_AXIS:   cmd_Axis(cmd, reply, size);    break; //axis
	case CMD_LEDS:   cmd_Leds(cmd, reply, size);    break; //leds
	case CMD_BLINK:  cmd_Blink(cmd, reply, size);   break; //blink
	case CMD_UNKNOWN: //No esta en la tabla
	default:          //Cualquier otro valor
		(void)snprintf(reply, size, "error: unknown command '%s' (type help)", cmd->name); //Desconocido
		break;
	}
}

//info: modo, que dispositivos contestaron, stream, ADC y uptime
static void cmd_Info(char *reply, size_t size)
{
	uint16_t raw = app_GetLastAdc(); //Ultima muestra del ADC

	(void)snprintf(reply, size, "mode %s | oled %s, rtc %s, mpu %s | stream %s | adc %u (%lu mV) | up %lu s",
	               (app_GetMode() == APP_MODE_CLOCK) ? "clock" : "accel",  //Modo actual
	               oled_IsPresent() ? "ok" : "--",                          //Pantalla
	               ds1307_IsPresent() ? "ok" : "--",                        //RTC
	               mpu6050_IsPresent() ? "ok" : "--",                       //Acelerometro
	               app_GetStream() ? "on" : "off",                          //Envio al PC
	               raw, (unsigned long)adc1_ToMillivolts(raw),              //ADC
	               (unsigned long)(HAL_GetTick() / 1000U));                 //Segundos desde el arranque
}

//mode, mode clock, mode accel
static void cmd_Mode(const cmd_t *cmd, char *reply, size_t size)
{
	if (cmd->argc == 0U) //Sin argumento: alterna
	{
		app_SetMode((app_GetMode() == APP_MODE_CLOCK) ? APP_MODE_ACCEL : APP_MODE_CLOCK); //Al otro modo
	}
	else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "clock") == 0)) //mode clock
	{
		app_SetMode(APP_MODE_CLOCK); //Modo hora
	}
	else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "accel") == 0)) //mode accel
	{
		app_SetMode(APP_MODE_ACCEL); //Modo acelerometro
	}
	else //Otra cosa
	{
		(void)snprintf(reply, size, "usage: mode [clock|accel]"); //Forma de uso
		return;                                                   //Sale de la funcion
	}
	(void)snprintf(reply, size, "ok: mode %s", (app_GetMode() == APP_MODE_CLOCK) ? "clock" : "accel"); //Confirma
}

//time HH:MM:SS
static void cmd_Time(const cmd_t *cmd, char *reply, size_t size)
{
	long t[3]; //horas, minutos, segundos

	if ((cmd->argc != 1U) || !cmd_ParseTriplet(cmd->argv[0], ':', t)) //Debe ser un argumento con formato HH:MM:SS
	{
		(void)snprintf(reply, size, "usage: time HH:MM:SS"); //Forma de uso
	}
	else if ((t[0] > 23L) || (t[1] > 59L) || (t[2] > 59L)) //Fuera de rango?
	{
		(void)snprintf(reply, size, "error: time out of range"); //Avisa
	}
	else if (!ds1307_SetTime((uint8_t)t[0], (uint8_t)t[1], (uint8_t)t[2])) //No se pudo escribir?
	{
		(void)snprintf(reply, size, "error: rtc not responding"); //El RTC no contesto
	}
	else //Todo bien
	{
		(void)snprintf(reply, size, "ok: time %02ld:%02ld:%02ld", t[0], t[1], t[2]); //Confirma
	}
}

//date DD/MM/AA o DD/MM/AAAA
static void cmd_Date(const cmd_t *cmd, char *reply, size_t size)
{
	long d[3]; //dia, mes, ano

	if ((cmd->argc != 1U) || !cmd_ParseTriplet(cmd->argv[0], '/', d)) //Debe ser DD/MM/AA
	{
		(void)snprintf(reply, size, "usage: date DD/MM/YY"); //Forma de uso
		return;                                              //Sale de la funcion
	}
	if (d[2] >= 2000L) //Escribieron el ano completo?
	{
		d[2] -= 2000L; //El DS1307 guarda solo 00..99
	}
	if ((d[0] < 1L) || (d[0] > 31L) || (d[1] < 1L) || (d[1] > 12L) || (d[2] > 99L)) //Fuera de rango?
	{
		(void)snprintf(reply, size, "error: date out of range"); //Avisa
	}
	else if (!ds1307_SetDate((uint8_t)d[0], (uint8_t)d[1], (uint8_t)d[2])) //No se pudo escribir?
	{
		(void)snprintf(reply, size, "error: rtc not responding"); //El RTC no contesto
	}
	else //Todo bien
	{
		(void)snprintf(reply, size, "ok: date %02ld/%02ld/20%02ld", d[0], d[1], d[2]); //Confirma
	}
}

//stream on | stream off
static void cmd_Stream(const cmd_t *cmd, char *reply, size_t size)
{
	if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "on") == 0)) //stream on
	{
		app_SetStream(true); //Empieza a mandar
	}
	else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "off") == 0)) //stream off
	{
		app_SetStream(false); //Deja de mandar
	}
	else //Otra cosa
	{
		(void)snprintf(reply, size, "usage: stream on|off"); //Forma de uso
		return;                                              //Sale de la funcion
	}
	(void)snprintf(reply, size, "ok: stream %s (format: $,ms,adc,ax_mg,ay_mg,az_mg)", app_GetStream() ? "on" : "off");
}

//axis x | y | z | all
static void cmd_Axis(const cmd_t *cmd, char *reply, size_t size)
{
	static const char *const names[] = {"x", "y", "z", "all"}; //En el mismo orden que app_axis_t
	uint8_t i;                                                  //Contador del recorrido

	if (cmd->argc == 1U) //Debe llegar justo 1 argumento
	{
		for (i = 0U; i < 4U; i++) //Busca el nombre
		{
			if (strcmp(cmd->argv[0], names[i]) == 0) //Coincide?
			{
				app_SetAxis((app_axis_t)i);                          //Cambia el eje
				(void)snprintf(reply, size, "ok: axis %s", names[i]); //Confirma
				return;                                              //Sale de la funcion
			}
		}
	}
	(void)snprintf(reply, size, "usage: axis x|y|z|all"); //Forma de uso
}

//leds auto | leds 0..100
static void cmd_Leds(const cmd_t *cmd, char *reply, size_t size)
{
	long level; //porcentaje pedido

	if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "auto") == 0)) //leds auto
	{
		app_SetLedLevel(APP_LEDS_AUTO);                                       //El potenciometro manda
		(void)snprintf(reply, size, "ok: leds auto (brightness = potentiometer)"); //Confirma
	}
	else if ((cmd->argc == 1U) && cmd_ParseNumber(cmd->argv[0], &level) && (level >= 0L) && (level <= 100L)) //leds N
	{
		app_SetLedLevel((int16_t)level);                    //Brillo fijo
		(void)snprintf(reply, size, "ok: leds %ld %%", level); //Confirma
	}
	else //Otra cosa
	{
		(void)snprintf(reply, size, "usage: leds auto|0..100"); //Forma de uso
	}
}

//blink <ms>, igual que en la tarea 3
static void cmd_Blink(const cmd_t *cmd, char *reply, size_t size)
{
	long period_ms; //periodo pedido

	if ((cmd->argc != 1U) || !cmd_ParseNumber(cmd->argv[0], &period_ms)) //Debe ser un numero
	{
		(void)snprintf(reply, size, "usage: blink <ms>"); //Forma de uso
	}
	else if ((period_ms < 0L) || !heartbeat_SetPeriod((uint32_t)period_ms)) //Fuera de rango?
	{
		(void)snprintf(reply, size, "error: blink accepts %u to %u ms", HEARTBEAT_MIN_MS, HEARTBEAT_MAX_MS);
	}
	else //Todo bien
	{
		(void)snprintf(reply, size, "ok: blink %ld ms", period_ms); //Confirma
	}
}

//Pasa un texto a numero entero; false si no es un numero completo
static bool cmd_ParseNumber(const char *text, long *value)
{
	char *end = NULL; //donde strtol deja de leer

	*value = strtol(text, &end, 10);           //Texto a numero en base 10
	return (end != text) && (*end == '\0');    //true si leyo algo y llego hasta el final
}

/* Parte "aa:bb:cc" (o con '/') en tres numeros. Cada campo debe tener 1 a 4
 * digitos, false si el formato no sirve */
static bool cmd_ParseTriplet(const char *text, char sep, long out[3])
{
	uint8_t field = 0U;  //campo que se esta leyendo (0, 1 o 2)
	uint8_t digits = 0U; //digitos del campo actual
	uint8_t i;           //posicion dentro del texto

	out[0] = 0L; //Arrancan en 0
	out[1] = 0L;
	out[2] = 0L;
	for (i = 0U; (text[i] != '\0') && (i < 16U); i++) //Recorre el texto, maximo 16 caracteres
	{
		if ((text[i] >= '0') && (text[i] <= '9') && (digits < 4U)) //Un digito que cabe?
		{
			out[field] = (out[field] * 10L) + (long)(text[i] - '0'); //Lo agrega al campo
			digits++;                                                 //Un digito mas
		}
		else if ((text[i] == sep) && (digits > 0U) && (field < 2U)) //Un separador valido?
		{
			field++;     //Siguiente campo
			digits = 0U; //Arranca sin digitos
		}
		else //Cualquier otra cosa
		{
			return false; //Formato invalido
		}
	}
	return (field == 2U) && (digits > 0U) && (text[i] == '\0'); //Deben quedar los tres campos completos
}
