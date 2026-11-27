/*
 * cmd_parser.h
 * Parte una linea de texto en un comando y sus argumentos (sin hardware)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _CMD_PARSER_H_
#define _CMD_PARSER_H_

#include <stdbool.h> //para poder usar bool, true y false
#include <stdint.h>  //para los tipos con tamano fijo, como uint8_t y uint32_t

#define CMD_MAX_ARGS 4U //maximo de argumentos de un comando

//Identidad de cada comando
typedef enum
{
	CMD_HELP,
	CMD_INFO,
	CMD_BLINK,
	CMD_ECHO,
	CMD_PWM,
	CMD_UNKNOWN //el que no esta en la tabla
} cmd_id_t;

//Sale de analizar una línea
typedef struct
{
	//cual comando es, CMD_UNKNOWN si no esta en la tabla
	cmd_id_t    id;
	//puntero al primer caracter de la primera palabra, tal como se escribio
	const char *name;
	uint8_t     argc;               //cantidad de argumentos despues del nombre
	/* arreglo de punteros, cada uno apunta al inicio de un argumento y
	 * termina en '\0' */
	const char *argv[CMD_MAX_ARGS];
	//true si llegaron mas argumentos de los permitidos
	bool        too_many_args;
} cmd_t;

/* Parte la linea en el mismo sitio (los separadores pasan a '\0'), devuelve
 * false si esta vacia. line y cmd son punteros, asi la funcion cambia la
 * linea y llena la estructura de quien llama */
bool cmdParser_Parse(char *line, cmd_t *cmd);

#endif /* _CMD_PARSER_H_ */
