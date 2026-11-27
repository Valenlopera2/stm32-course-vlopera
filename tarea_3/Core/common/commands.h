/*
 * commands.h
 * Que hace cada comando
 * Autor: Valentina Lopera Urrego
 */

#ifndef _COMMANDS_H_
#define _COMMANDS_H_

#include <stddef.h>     //para size_t, el tipo que se usa para tamanos
#include "cmd_parser.h" //para partir la linea en palabras (cmdParser_Parse)

/* Ejecuta el comando y escribe la respuesta (una linea, sin fin de linea) en
 * reply. cmd y reply son punteros, el comando se lee y la respuesta se
 * escribe sin copiar nada */
void commands_Execute(const cmd_t *cmd, char *reply, size_t reply_size);

#endif /* _COMMANDS_H_ */
