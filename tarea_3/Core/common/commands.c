/*
 * commands.c
 * Que hace cada comando; sin codigo de UART en este archivo.
 * Autor: Valentina Lopera Urrego
 */

#include <stdio.h>         //para armar textos, snprintf escribe un texto dentro de una variable
#include <stdlib.h>        //para pasar un texto a numero con strtol
#include "stm32f4xx_hal.h" //la libreria HAL de ST (UART, DMA, GPIO, timers, interrupciones)
#include "commands.h"      //para ejecutar el comando escrito (commands_Execute)
#include "heartbeat.h"     //para cambiar y leer el periodo del LED (blink e info)
#include "pwm.h"           //para arrancar el PWM y cambiar el ciclo de trabajo

static void cmd_Blink(const cmd_t *cmd, char *reply, size_t size); //Prototipo: comando blink
static void cmd_Echo(const cmd_t *cmd, char *reply, size_t size);  //Prototipo: comando echo
static void cmd_Pwm(const cmd_t *cmd, char *reply, size_t size);   //Prototipo: comando pwm

/* Ejecuta un comando ya analizado y escribe la respuesta en reply (una
 * linea). Con enum y switch cada llamada es directa, sin punteros a funcion.
 * cmd y reply son punteros, asi se lee el comando y se escribe la respuesta
 * sin copiar nada */
void commands_Execute(const cmd_t *cmd, char *reply, size_t size)
{
	/* cmd es un puntero y la flecha -> llega a un campo de la estructura a
	 * la que apunta */
	if (cmd->too_many_args) //Llegaron demasiados argumentos?
	{
		(void)snprintf(reply, size, "error: too many arguments"); //snprintf escribe en reply sin pasarse de size
		return;                                                   //Sale de la funcion
	}

	switch (cmd->id) //Se decide que comando es
	{
	case CMD_HELP:                  //Caso donde escribieron help
		(void)snprintf(reply, size, //Escribe la respuesta en reply
		               "commands: help, info, blink <ms>, echo <text>, "
		               "pwm <0..100>");
		break;                                                     //Termina este caso
	case CMD_INFO:                                                 //Caso donde escribieron info
		(void)snprintf(reply, size, "uptime %lu ms, blink %lu ms", //Respuesta de info: uptime y periodo del LED
		               (unsigned long)HAL_GetTick(),               //HAL_GetTick da los ms desde que arranco el SysTick
		               (unsigned long)heartbeat_GetPeriod());
		break;                                                          //Termina este caso
	case CMD_BLINK:                                                     //Caso donde escribieron blink
		cmd_Blink(cmd, reply, size);                                    //Ejecuta blink
		break;                                                          //Termina este caso
	case CMD_ECHO:                                                      //Caso donde escribieron echo
		cmd_Echo(cmd, reply, size);                                     //Ejecuta echo
		break;                                                          //Termina este caso
	case CMD_PWM:                                                       //Caso donde escribieron pwm
		cmd_Pwm(cmd, reply, size);                                      //Ejecuta pwm
		break;                                                          //Termina este caso
	case CMD_UNKNOWN:                                                   //Caso donde no esta en la tabla de comandos
	default:                                                            //Caso donde es cualquier otro valor
		(void)snprintf(reply, size, "error: unknown command '%s' (type help)", //Respuesta: comando desconocido
		               cmd->name);
		break; //Termina este caso
	}
}

/* blink <ms>, revisa que el argumento sea un entero en el rango y cambia el
 * periodo del heartbeat */
static void cmd_Blink(const cmd_t *cmd, char *reply, size_t size)
{
	/* puntero, strtol deja aqui donde dejo de leer numeros (empieza en NULL,
	 * o sea apuntando a nada) */
	char *end = NULL; //Donde strtol deja de leer, empieza en NULL
	long period_ms;   //Periodo pedido

	if (cmd->argc != 1U) //Debe llegar justo 1 argumento
	{
		(void)snprintf(reply, size, "usage: blink <ms>"); //Respuesta: forma de usar blink
		return;                                           //Sale de la funcion
	}

	/* strtol pasa el texto a numero (base 10). &end es la direccion del
	 * puntero end, asi strtol lo puede llenar */
	period_ms = strtol(cmd->argv[0], &end, 10);  //Pasa el texto a numero (base 10)
	if ((end == cmd->argv[0]) || (*end != '\0')) //No era un numero completo?
	{
		(void)snprintf(reply, size, "error: '%s' is not a number", //no era un numero completo
		               cmd->argv[0]);
	}
	else if ((period_ms < 0L) || !heartbeat_SetPeriod((uint32_t)period_ms)) //Fuera de rango o no lo acepto?
	{
		(void)snprintf(reply, size, "error: blink accepts %u to %u ms", //Respuesta: fuera de rango
		               HEARTBEAT_MIN_MS, HEARTBEAT_MAX_MS);             //fuera de rango
	}
	else //Si no
	{
		(void)snprintf(reply, size, "ok: blink %ld ms", period_ms); //Respuesta: blink aceptado
	}
}

/* echo <text>, devuelve los argumentos separados por un espacio. Se detiene
 * antes si reply se llena y el texto siempre termina en '\0' */
static void cmd_Echo(const cmd_t *cmd, char *reply, size_t size)
{
	size_t used = 0U; //caracteres que ya hay en reply
	uint8_t i;        //Contador del recorrido
	int written;      //Caracteres que escribio snprintf

	reply[0] = '\0';                 //sin argumentos la respuesta queda vacia
	for (i = 0U; i < cmd->argc; i++) //Recorre los argumentos
	{
		/* En el primer sitio libre, un espacio (menos antes de la palabra 1)
		 * y la palabra. &reply[used] es la direccion del primer sitio libre
		 * de reply */
		written = snprintf(&reply[used], size - used, "%s%s", //Escribe la palabra en el primer sitio libre
		                   (i == 0U) ? "" : " ", cmd->argv[i]);

		/* snprintf devuelve cuantos caracteres manejo, sin el '\0'. Si es
		 * negativo hubo error y si es igual o mayor al espacio quedo
		 * cortado, entonces se para aqui */
		if ((written < 0) || ((size_t)written >= (size - used))) //Hubo error o quedo cortado?
		{
			break; //Termina este caso
		}
		used += (size_t)written; //la siguiente palabra va justo despues de esta
	}
}

/* pwm <percent>, revisa que el argumento sea un entero de 0 a 100 y cambia
 * el ciclo de trabajo */
static void cmd_Pwm(const cmd_t *cmd, char *reply, size_t size)
{
	/* puntero, strtol deja aqui donde dejo de leer numeros (empieza en NULL,
	 * o sea apuntando a nada) */
	char *end = NULL; //Donde strtol deja de leer, empieza en NULL
	long percent;     //Porcentaje pedido

	if (cmd->argc != 1U) //Debe llegar justo 1 argumento
	{
		(void)snprintf(reply, size, "usage: pwm <0..100>"); //Respuesta: forma de usar pwm
		return;                                             //Sale de la funcion
	}

	percent = strtol(cmd->argv[0], &end, 10);    //Pasa el texto a numero (base 10)
	if ((end == cmd->argv[0]) || (*end != '\0')) //No era un numero completo?
	{
		(void)snprintf(reply, size, "error: '%s' is not a number", //Respuesta: no es un numero
		               cmd->argv[0]);
	}
	else if ((percent < 0L) || (percent > 100L)) //Esta fuera de 0 a 100?
	{
		(void)snprintf(reply, size, "error: pwm accepts 0 to 100 %%"); //%% imprime un %
	}
	else if (!pwm_SetDuty((uint32_t)percent)) //pwm_SetDuty dio false: no se arranco
	{
		(void)snprintf(reply, size, //pwm_Init() no se llamo
		               "error: pwm is not started in this application");
	}
	else //Si no
	{
		(void)snprintf(reply, size, "ok: pwm %ld %%", percent); //Respuesta: pwm aceptado
	}
}
