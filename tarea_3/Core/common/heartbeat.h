/*
 * heartbeat.h
 * Latido del sistema: TIM2 + LED LD2 (PA5)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _HEARTBEAT_H_
#define _HEARTBEAT_H_

#include <stdbool.h> //para poder usar bool, true y false
#include <stdint.h>  //para los tipos con tamano fijo, como uint8_t y uint32_t

#define HEARTBEAT_MIN_MS 50U   //periodo minimo permitido
#define HEARTBEAT_MAX_MS 5000U //periodo maximo permitido

void     heartbeat_Init(uint32_t toggle_ms);      //arranca el TIM2 y el LED
bool     heartbeat_SetPeriod(uint32_t toggle_ms); //lo usa el comando blink
uint32_t heartbeat_GetPeriod(void);               //lo usa el comando info

#endif /* _HEARTBEAT_H_ */
