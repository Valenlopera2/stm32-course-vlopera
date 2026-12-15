/*
 * ws2812.h
 * Tira de LEDs WS2812B (NeoPixel) manejada con el MOSI de SPI1 (PA7, D11)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _WS2812_H_ //Si todavia no se incluyo este archivo...
#define _WS2812_H_ //...se marca como incluido (asi no se repite)

#include <stdbool.h> //para poder usar bool, true y false
#include <stdint.h>  //para los tipos con tamano fijo, como uint8_t
#include "stm32f4xx_hal.h" //para SPI_HandleTypeDef

#define WS2812_LED_COUNT 4U //cantidad de LEDs de la tira

void ws2812_Init(SPI_HandleTypeDef *hspi);                           //guarda el SPI (ya configurado en main.c) y apaga la tira
void ws2812_SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b); //color de un LED (se ve despues de ws2812_Show)
void ws2812_GetPixel(uint16_t index, uint8_t *r, uint8_t *g, uint8_t *b); //color guardado de un LED (para la pantalla)
void ws2812_Clear(void);                                             //todos los LEDs apagados (en memoria)
void ws2812_SetBrightness(uint8_t level);                            //brillo global 0 a 255
bool ws2812_Show(void);                                              //manda los colores a la tira por DMA, false si sigue ocupada
void ws2812_TxDone(void);                                            //la llama HAL_SPI_TxCpltCallback: el DMA termino

#endif /* _WS2812_H_ */
