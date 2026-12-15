/*
 * font5x7.h
 * Fuente de 5x7 pixeles para los caracteres ASCII imprimibles (' ' a '~')
 * Autor: Valentina Lopera Urrego
 */

#ifndef _FONT5X7_H_ //Si todavia no se incluyo este archivo...
#define _FONT5X7_H_ //...se marca como incluido (asi no se repite)

#include <stdint.h> //para los tipos con tamano fijo, como uint8_t

#define FONT_WIDTH  5U   //columnas de cada letra
#define FONT_FIRST  0x20 //primer caracter de la tabla (espacio)
#define FONT_LAST   0x7E //ultimo caracter de la tabla (~)

/* Cada caracter son 5 columnas; en cada byte el bit 0 es el pixel de arriba */
extern const uint8_t font5x7[FONT_LAST - FONT_FIRST + 1][FONT_WIDTH]; //La tabla vive en font5x7.c; aqui solo se avisa que existe

#endif /* _FONT5X7_H_ */
