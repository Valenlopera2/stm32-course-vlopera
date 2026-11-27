/*
 * commands.c
 * Que hace cada comando; sin codigo de UART en este archivo.
 * Autor: Valentina Lopera Urrego
 */

#include <stdio.h>
#include <stdlib.h>
#include "stm32f4xx_hal.h"
#include "commands.h"
#include "heartbeat.h"
#include "pwm.h"

static void cmd_Blink(const cmd_t *cmd, char *reply, size_t size);
static void cmd_Echo(const cmd_t *cmd, char *reply, size_t size);
static void cmd_Pwm(const cmd_t *cmd, char *reply, size_t size);

/* Ejecuta un comando ya analizado y escribe la respuesta en reply (una
 * linea). Con enum y switch cada llamada es directa, sin punteros a funcion.
 * cmd y reply son punteros, asi se lee el comando y se escribe la respuesta
 * sin copiar nada */
void commands_Execute(const cmd_t *cmd, char *reply, size_t size)
{
	/* cmd es un puntero y la flecha -> llega a un campo de la estructura a
	 * la que apunta */
	if (cmd->too_many_args)
	{
		//snprintf escribe en reply sin pasarse de size
		(void)snprintf(reply, size, "error: too many arguments");
		return;
	}

	switch (cmd->id)
	{
	case CMD_HELP:
		(void)snprintf(reply, size,
		               "commands: help, info, blink <ms>, echo <text>, "
		               "pwm <0..100>");
		break;
	case CMD_INFO:
		(void)snprintf(reply, size, "uptime %lu ms, blink %lu ms",
		               //HAL_GetTick da los ms desde que arranco el SysTick
		               (unsigned long)HAL_GetTick(),
		               (unsigned long)heartbeat_GetPeriod());
		break;
	case CMD_BLINK:
		cmd_Blink(cmd, reply, size);
		break;
	case CMD_ECHO:
		cmd_Echo(cmd, reply, size);
		break;
	case CMD_PWM:
		cmd_Pwm(cmd, reply, size);
		break;
	case CMD_UNKNOWN:
	default:
		(void)snprintf(reply, size, "error: unknown command '%s' (type help)",
		               cmd->name);
		break;
	}
}

/* blink <ms>, revisa que el argumento sea un entero en el rango y cambia el
 * periodo del heartbeat */
static void cmd_Blink(const cmd_t *cmd, char *reply, size_t size)
{
	/* puntero, strtol deja aqui donde dejo de leer numeros (empieza en NULL,
	 * o sea apuntando a nada) */
	char *end = NULL;
	long period_ms;

	if (cmd->argc != 1U)
	{
		(void)snprintf(reply, size, "usage: blink <ms>");
		return;
	}

	/* strtol pasa el texto a numero (base 10). &end es la direccion del
	 * puntero end, asi strtol lo puede llenar */
	period_ms = strtol(cmd->argv[0], &end, 10);
	if ((end == cmd->argv[0]) || (*end != '\0'))
	{
		//no era un numero completo
		(void)snprintf(reply, size, "error: '%s' is not a number",
		               cmd->argv[0]);
	}
	else if ((period_ms < 0L) || !heartbeat_SetPeriod((uint32_t)period_ms))
	{
		(void)snprintf(reply, size, "error: blink accepts %u to %u ms",
		               HEARTBEAT_MIN_MS, HEARTBEAT_MAX_MS); //fuera de rango
	}
	else
	{
		(void)snprintf(reply, size, "ok: blink %ld ms", period_ms);
	}
}

/* echo <text>, devuelve los argumentos separados por un espacio. Se detiene
 * antes si reply se llena y el texto siempre termina en '\0' */
static void cmd_Echo(const cmd_t *cmd, char *reply, size_t size)
{
	size_t used = 0U; //caracteres que ya hay en reply
	uint8_t i;
	int written;

	reply[0] = '\0'; //sin argumentos la respuesta queda vacia
	for (i = 0U; i < cmd->argc; i++)
	{
		/* En el primer sitio libre, un espacio (menos antes de la palabra 1)
		 * y la palabra. &reply[used] es la direccion del primer sitio libre
		 * de reply */
		written = snprintf(&reply[used], size - used, "%s%s",
		                   (i == 0U) ? "" : " ", cmd->argv[i]);

		/* snprintf devuelve cuantos caracteres manejo, sin el '\0'. Si es
		 * negativo hubo error y si es igual o mayor al espacio quedo
		 * cortado, entonces se para aqui */
		if ((written < 0) || ((size_t)written >= (size - used)))
		{
			break;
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
	char *end = NULL;
	long percent;

	if (cmd->argc != 1U)
	{
		(void)snprintf(reply, size, "usage: pwm <0..100>");
		return;
	}

	percent = strtol(cmd->argv[0], &end, 10);
	if ((end == cmd->argv[0]) || (*end != '\0'))
	{
		(void)snprintf(reply, size, "error: '%s' is not a number",
		               cmd->argv[0]);
	}
	else if ((percent < 0L) || (percent > 100L))
	{
		//%% imprime un %
		(void)snprintf(reply, size, "error: pwm accepts 0 to 100 %%");
	}
	else if (!pwm_SetDuty((uint32_t)percent))
	{
		//pwm_Init() no se llamo
		(void)snprintf(reply, size,
		               "error: pwm is not started in this application");
	}
	else
	{
		(void)snprintf(reply, size, "ok: pwm %ld %%", percent);
	}
}
