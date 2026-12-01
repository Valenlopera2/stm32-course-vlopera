/*
 * ws2812.h
 * Tira de LEDs WS2812B (NeoPixel) manejada con el MOSI de SPI1 (PA7, D11)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _WS2812_H_
#define _WS2812_H_

#include <stdbool.h> //para poder usar bool, true y false
#include <stdint.h>  //para los tipos con tamano fijo, como uint8_t

#define WS2812_LED_COUNT 8U //cantidad de LEDs de la tira, cambialo segun la tuya (maximo ~60 por la RAM y la corriente)

void ws2812_Init(void);                                              //configura SPI1 a 4 MHz con su DMA y apaga la tira
void ws2812_SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b); //color de un LED (se ve despues de ws2812_Show)
void ws2812_Clear(void);                                             //todos los LEDs apagados (en memoria)
void ws2812_SetBrightness(uint8_t level);                            //brillo global 0 a 255
bool ws2812_Show(void);                                              //manda los colores a la tira por DMA, false si sigue ocupada

#endif /* _WS2812_H_ */
