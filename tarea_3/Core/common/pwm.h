/*
 * pwm.h
 * Una salida PWM: TIM3 canal 1 en PA6 (Arduino D12), 1 kHz
 * Autor: Valentina Lopera Urrego
 */

#ifndef _PWM_H_
#define _PWM_H_

#include <stdbool.h>
#include <stdint.h>

void     pwm_Init(void);                //arranca la salida en 0 %
//0 a 100, false si esta fuera de rango o no se arranco
bool     pwm_SetDuty(uint32_t percent);
//ultimo ciclo de trabajo programado, en %
uint32_t pwm_GetDuty(void);

#endif /* _PWM_H_ */
