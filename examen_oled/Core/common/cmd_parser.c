/*
 * cmd_parser.c
 * Parser de comandos: sin hardware, tambien compila en un PC.
 * Autor: Valentina Lopera Urrego
 */

#include <string.h>     //para comparar dos textos con strcmp
#include "cmd_parser.h" //para partir la linea en palabras (cmdParser_Parse)

//Una fila de la tabla, la palabra que se escribe y el comando que le toca
typedef struct
{
	const char *name; //La palabra que se escribe
	cmd_id_t    id;   //Cual comando es
} cmd_entry_t;

static const cmd_entry_t cmd_table[] = { //Tabla de comandos, para agregar uno nuevo se pone una fila aqui
	{ "help",   CMD_HELP   },            //help es CMD_HELP
	{ "info",   CMD_INFO   },            //info es CMD_INFO
	{ "mode",   CMD_MODE   },            //mode es CMD_MODE
	{ "time",   CMD_TIME   },            //time es CMD_TIME
	{ "date",   CMD_DATE   },            //date es CMD_DATE
	{ "stream", CMD_STREAM },            //stream es CMD_STREAM
	{ "axis",   CMD_AXIS   },            //axis es CMD_AXIS
	{ "leds",   CMD_LEDS   },            //leds es CMD_LEDS
	{ "blink",  CMD_BLINK  },            //blink es CMD_BLINK
};

//cantidad de filas de la tabla
#define CMD_TABLE_LEN (sizeof cmd_table / sizeof cmd_table[0])

static bool is_separator(char c); //Prototipo: dice si un caracter separa palabras

/* Parte la linea en palabras en el mismo sitio, cada separador pasa a '\0'.
 * La primera palabra se busca en la tabla y las demas son los argumentos.
 * Devuelve false si la linea esta vacia */
bool cmdParser_Parse(char *line, cmd_t *cmd)
{
	/* arreglo de punteros, cada uno apunta al inicio de una palabra (nombre
	 * mas argumentos) */
	const char *words[CMD_MAX_ARGS + 1U]; //Donde empieza cada palabra
	uint8_t word_count = 0U;              //Cuantas palabras van
	char *cursor = line;                  //puntero que va recorriendo la linea caracter por caracter
	size_t i;                             //Contador del recorrido
	uint8_t j;                            //Contador de argumentos

	cmd->too_many_args = false; //Parte sin exceso de argumentos

	while (*cursor != '\0') //Partiendo la linea en palabras, cada separador pasa a '\0'
	{
		if (is_separator(*cursor)) //Es un separador?
		{
			*cursor = '\0'; //el * entra a lo que apunta cursor, cambia ese caracter por '\0'
			cursor++;       //Avanza al siguiente caracter
		}
		else if (word_count == (CMD_MAX_ARGS + 1U)) //Ya hay el maximo de palabras?
		{
			cmd->too_many_args = true; //ya no caben mas palabras
			break;                     //Sale del ciclo
		}
		else //Si no
		{
			/* Se guarda la direccion donde empieza la palabra */
			words[word_count] = cursor;                         //Aqui empieza una palabra
			word_count++;                                       //Una palabra mas
			while ((*cursor != '\0') && !is_separator(*cursor)) //Avanza hasta el final de la palabra
			{
				cursor++; //avanzando hasta el final de la palabra
			}
		}
	}
	if (word_count == 0U) //No hubo ninguna palabra?
	{
		return false; //linea vacia
	}

	/* Buscando la primera palabra en la tabla. la flecha -> llega al campo
	 * name de la estructura a la que apunta cmd */
	cmd->name = words[0];                //El nombre es la primera palabra
	cmd->id = CMD_UNKNOWN;               //Por defecto es desconocido
	for (i = 0U; i < CMD_TABLE_LEN; i++) //Recorre la tabla de comandos
	{
		if (strcmp(words[0], cmd_table[i].name) == 0) //Coincide con esta fila?
		{
			cmd->id = cmd_table[i].id; //Lo encontro: toma su identidad
			break;                     //Sale del ciclo
		}
	}

	cmd->argc = (uint8_t)(word_count - 1U); //Las palabras que quedan son los argumentos
	for (j = 0U; j < cmd->argc; j++)        //Recorre los argumentos
	{
		cmd->argv[j] = words[j + 1U]; //Cada argumento apunta a su palabra
	}
	return true; //Devuelve true
}

//Dice si un caracter separa palabras, espacio, tab o fin de linea
static bool is_separator(char c)
{
	return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n'); //Verdadero si es espacio, tab o fin de linea
}
