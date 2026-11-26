/*
 * heartbeat.h
 * Latido del sistema: TIM2 + LED LD2 (PA5)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _HEARTBEAT_H_
#define _HEARTBEAT_H_

#include <stdbool.h>
#include <stdint.h>

#define HEARTBEAT_MIN_MS 50U
#define HEARTBEAT_MAX_MS 5000U

void     heartbeat_Init(uint32_t toggle_ms);
bool     heartbeat_SetPeriod(uint32_t toggle_ms); /* lo usara el comando "blink" */
uint32_t heartbeat_GetPeriod(void);

#endif /* _HEARTBEAT_H_ */
