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

/* Ejecuta un comando ya analizado y escribe su respuesta en reply (una linea).
 * enum + switch hace que cada llamada sea directa: sin punteros a funcion. */
void commands_Execute(const cmd_t *cmd, char *reply, size_t size)
{
	if (cmd->too_many_args)
	{
		(void)snprintf(reply, size, "error: too many arguments");
		return;
	}

	switch (cmd->id)
	{
	case CMD_HELP:
		(void)snprintf(reply, size,
		               "commands: help, info, blink <ms>, echo <text>, pwm <0..100>");
		break;
	case CMD_INFO:
		(void)snprintf(reply, size, "uptime %lu ms, blink %lu ms",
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
		(void)snprintf(reply, size, "error: unknown command '%s' (type help)", cmd->name);
		break;
	}
}

/* "blink <ms>": revisa que el argumento sea un entero en el rango permitido
 * y luego cambia el periodo del heartbeat */
static void cmd_Blink(const cmd_t *cmd, char *reply, size_t size)
{
	char *end = NULL;
	long period_ms;

	if (cmd->argc != 1U)
	{
		(void)snprintf(reply, size, "usage: blink <ms>");
		return;
	}

	period_ms = strtol(cmd->argv[0], &end, 10);
	if ((end == cmd->argv[0]) || (*end != '\0'))
	{
		(void)snprintf(reply, size, "error: '%s' is not a number", cmd->argv[0]);
	}
	else if ((period_ms < 0L) || !heartbeat_SetPeriod((uint32_t)period_ms))
	{
		(void)snprintf(reply, size, "error: blink accepts %u to %u ms",
		               HEARTBEAT_MIN_MS, HEARTBEAT_MAX_MS);
	}
	else
	{
		(void)snprintf(reply, size, "ok: blink %ld ms", period_ms);
	}
}

/* "echo <text>": copia los argumentos de vuelta, separados por un espacio.
 * Se detiene antes si reply se llena; el texto siempre termina en '\0'. */
static void cmd_Echo(const cmd_t *cmd, char *reply, size_t size)
{
	size_t used = 0U; /* caracteres que ya estan en reply */
	uint8_t i;
	int written;

	reply[0] = '\0'; /* sin argumentos: respuesta vacia */
	for (i = 0U; i < cmd->argc; i++)
	{
		/* En el primer sitio libre: un espacio (menos antes de la palabra 1) y la palabra */
		written = snprintf(&reply[used], size - used, "%s%s",
		                   (i == 0U) ? "" : " ", cmd->argv[i]);

		/* snprintf devuelve cuantos caracteres manejo, sin el '\0'.
		 * Negativo = error; igual o mayor que el espacio = cortado: parar aqui */
		if ((written < 0) || ((size_t)written >= (size - used)))
		{
			break;
		}
		used += (size_t)written; /* la siguiente palabra va justo despues de esta */
	}
}

/* "pwm <percent>": revisa que el argumento sea un entero de 0 a 100
 * y luego cambia el ciclo de trabajo de la salida PWM */
static void cmd_Pwm(const cmd_t *cmd, char *reply, size_t size)
{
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
		(void)snprintf(reply, size, "error: '%s' is not a number", cmd->argv[0]);
	}
	else if ((percent < 0L) || (percent > 100L))
	{
		(void)snprintf(reply, size, "error: pwm accepts 0 to 100 %%");
	}
	else if (!pwm_SetDuty((uint32_t)percent))
	{
		(void)snprintf(reply, size, "error: pwm is not started in this application");
	}
	else
	{
		(void)snprintf(reply, size, "ok: pwm %ld %%", percent);
	}
}
