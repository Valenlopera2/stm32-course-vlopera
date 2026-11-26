/*
 * cmd_parser.c
 * Parser de comandos: sin hardware, tambien compila en un PC.
 * Autor: Valentina Lopera Urrego
 */

#include <string.h>
#include "cmd_parser.h"

typedef struct
{
	const char *name;
	cmd_id_t    id;
} cmd_entry_t;

static const cmd_entry_t cmd_table[] = {
	{ "help",  CMD_HELP  },
	{ "info",  CMD_INFO  },
	{ "blink", CMD_BLINK },
	{ "echo",  CMD_ECHO  },
	{ "pwm",   CMD_PWM   },
};

#define CMD_TABLE_LEN (sizeof cmd_table / sizeof cmd_table[0])

static bool is_separator(char c);

/* Parte la linea en palabras, en el mismo sitio: cada separador pasa a '\0'.
 * La primera palabra se busca en cmd_table; las demas son los argumentos.
 * Devuelve false si la linea esta vacia. */
bool cmdParser_Parse(char *line, cmd_t *cmd)
{
	const char *words[CMD_MAX_ARGS + 1U];
	uint8_t word_count = 0U;
	char *cursor = line;
	size_t i;
	uint8_t j;

	cmd->too_many_args = false;

	/* 1. Partiendo la linea en palabras: cada separador pasa a '\0' */
	while (*cursor != '\0')
	{
		if (is_separator(*cursor))
		{
			*cursor = '\0';
			cursor++;
		}
		else if (word_count == (CMD_MAX_ARGS + 1U))
		{
			cmd->too_many_args = true;
			break;
		}
		else
		{
			words[word_count] = cursor;
			word_count++;
			while ((*cursor != '\0') && !is_separator(*cursor))
			{
				cursor++;
			}
		}
	}
	if (word_count == 0U)
	{
		return false; /* linea vacia */
	}

	/* 2. Buscando la primera palabra en la tabla */
	cmd->name = words[0];
	cmd->id = CMD_UNKNOWN;
	for (i = 0U; i < CMD_TABLE_LEN; i++)
	{
		if (strcmp(words[0], cmd_table[i].name) == 0)
		{
			cmd->id = cmd_table[i].id;
			break;
		}
	}

	/* 3. Las palabras que quedan son los argumentos */
	cmd->argc = (uint8_t)(word_count - 1U);
	for (j = 0U; j < cmd->argc; j++)
	{
		cmd->argv[j] = words[j + 1U];
	}
	return true;
}

/* Verdadero para los caracteres que separan palabras: espacio, tab y fines de linea */
static bool is_separator(char c)
{
	return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');
}
