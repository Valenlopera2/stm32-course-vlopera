/*
 * oled.h
 * Pantalla OLED SSD1306 de 128x64 por I2C (direccion 0x3C)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _OLED_H_ //Si todavia no se incluyo este archivo...
#define _OLED_H_ //...se marca como incluido (asi no se repite)

#include <stdbool.h> //para poder usar bool, true y false
#include <stdint.h>  //para los tipos con tamano fijo, como uint8_t
#include "stm32f4xx_hal.h" //para I2C_HandleTypeDef

#define OLED_ADDR   0x3CU //direccion de 7 bits (algunos modulos dicen 0x78, que es 0x3C corrido)
#define OLED_WIDTH  128U  //columnas
#define OLED_HEIGHT 64U   //filas
#define OLED_PAGES  (OLED_HEIGHT / 8U) //la RAM del SSD1306 va en paginas de 8 filas

//Lo que devuelve oled_FlushStep despues de mandar una pagina
typedef enum { //Lo que devuelve oled_FlushStep
	OLED_STEP_MORE,  //la pagina salio bien y faltan mas
	OLED_STEP_DONE,  //salio la ultima pagina: cuadro completo
	OLED_STEP_ERROR  //la pagina NO salio (el I2C fallo): hay que recuperar la pantalla
} oled_step_t; //oled_step_t: el tipo de ese resultado

bool oled_Init(I2C_HandleTypeDef *hi2c);                                //guarda el bus y manda la secuencia de arranque, false si no responde
bool oled_IsPresent(void);                                              //true si el ultimo oled_Init() encontro la pantalla
void oled_Clear(void);                                                  //borra el framebuffer (no la pantalla)
void oled_SetPixel(int16_t x, int16_t y, bool on);                      //prende o apaga un pixel del framebuffer
void oled_DrawVLine(int16_t x, int16_t y0, int16_t y1);                 //linea vertical entre y0 y y1
void oled_DrawHLine(int16_t x0, int16_t x1, int16_t y, uint8_t dotted); //linea horizontal, dotted = cada cuantos pixeles (1 = continua)
void oled_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h);         //solo el borde de un rectangulo de w x h
void oled_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on); //rectangulo relleno (on = prendido, false = borra)
void oled_DrawCircle(int16_t xc, int16_t yc, int16_t r, bool fill);     //circulo de radio r, relleno o solo el borde
void oled_SetTextColor(bool on);                                        //true = letras prendidas, false = apagadas (texto sobre fondo relleno)
void oled_DrawChar(int16_t x, int16_t y, char c, uint8_t scale);        //un caracter, scale 1 = 5x7, 2 = 10x14...
void oled_DrawString(int16_t x, int16_t y, const char *text, uint8_t scale); //un texto, cada letra ocupa 6*scale columnas
oled_step_t oled_FlushStep(void);                                       //envia UNA pagina del framebuffer y dice como le fue
void oled_FlushReset(void);                                             //el siguiente oled_FlushStep empieza en la pagina 0
bool oled_FlushAll(void);                                               //envia las 8 paginas de una vez (bloquea ~25 ms), false si fallo
bool oled_KeepAlive(void);                                              //reenvia la configuracion (sin apagar la pantalla), false si fallo
uint32_t oled_GetErrors(void);                                          //mensajes I2C que han fallado desde que arranco el programa

#endif /* _OLED_H_ */
