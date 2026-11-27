/*
 * cmd_parser.c
 * Parser de comandos: sin hardware, tambien compila en un PC.
 * Autor: Valentina Lopera Urrego
 */

#include <string.h>
#include "cmd_parser.h"

//Una fila de la tabla, la palabra que se escribe y el comando que le toca
typedef struct
{
	const char *name;
	cmd_id_t    id;
} cmd_entry_t;

//Tabla de comandos, para agregar uno nuevo se pone una fila aqui
static const cmd_entry_t cmd_table[] = {
	{ "help",  CMD_HELP  },
	{ "info",  CMD_INFO  },
	{ "blink", CMD_BLINK },
	{ "echo",  CMD_ECHO  },
	{ "pwm",   CMD_PWM   },
};

//cantidad de filas de la tabla
#define CMD_TABLE_LEN (sizeof cmd_table / sizeof cmd_table[0])

static bool is_separator(char c);

/* Parte la linea en palabras en el mismo sitio, cada separador pasa a '\0'.
 * La primera palabra se busca en la tabla y las demas son los argumentos.
 * Devuelve false si la linea esta vacia */
bool cmdParser_Parse(char *line, cmd_t *cmd)
{
	/* arreglo de punteros, cada uno apunta al inicio de una palabra (nombre
	 * mas argumentos) */
	const char *words[CMD_MAX_ARGS + 1U];
	uint8_t word_count = 0U;
	//puntero que va recorriendo la linea caracter por caracter
	char *cursor = line;
	size_t i;
	uint8_t j;

	cmd->too_many_args = false;

	//Partiendo la linea en palabras, cada separador pasa a '\0'
	while (*cursor != '\0')
	{
		if (is_separator(*cursor))
		{
			//el * entra a lo que apunta cursor, cambia ese caracter por '\0'
			*cursor = '\0';
			cursor++;
		}
		else if (word_count == (CMD_MAX_ARGS + 1U))
		{
			cmd->too_many_args = true; //ya no caben mas palabras
			break;
		}
		else
		{
			//guarda la direccion donde empieza la palabra
			words[word_count] = cursor; //aqui empieza una palabra
			word_count++;
			while ((*cursor != '\0') && !is_separator(*cursor))
			{
				cursor++; //avanzando hasta el final de la palabra
			}
		}
	}
	if (word_count == 0U)
	{
		return false; //linea vacia
	}

	/* Buscando la primera palabra en la tabla. la flecha -> llega al campo
	 * name de la estructura a la que apunta cmd */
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

	//Las palabras que quedan son los argumentos
	cmd->argc = (uint8_t)(word_count - 1U);
	for (j = 0U; j < cmd->argc; j++)
	{
		cmd->argv[j] = words[j + 1U];
	}
	return true;
}

//Dice si un caracter separa palabras, espacio, tab o fin de linea
static bool is_separator(char c)
{
	return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');
}
