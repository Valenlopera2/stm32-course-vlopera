/*
 * cmd_parser.h
 * Parte una linea de texto en un comando y sus argumentos (sin hardware)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _CMD_PARSER_H_
#define _CMD_PARSER_H_

#include <stdbool.h>
#include <stdint.h>

#define CMD_MAX_ARGS 4U

typedef enum
{
	CMD_HELP,
	CMD_INFO,
	CMD_BLINK,
	CMD_ECHO,
	CMD_PWM,
	CMD_UNKNOWN
} cmd_id_t;

typedef struct
{
	cmd_id_t    id;                 /* cual comando; CMD_UNKNOWN si no esta en la tabla */
	const char *name;               /* la primera palabra, como se escribio */
	uint8_t     argc;               /* cantidad de argumentos despues del nombre */
	const char *argv[CMD_MAX_ARGS]; /* los argumentos, cada uno termina en '\0' */
	bool        too_many_args;
} cmd_t;

/* Parte 'line' en el mismo sitio: los separadores pasan a '\0'. Devuelve false si la linea esta vacia. */
bool cmdParser_Parse(char *line, cmd_t *cmd);

#endif /* _CMD_PARSER_H_ */
