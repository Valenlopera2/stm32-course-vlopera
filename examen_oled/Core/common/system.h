/*
 * system.h
 * Reloj del sistema y trampa de errores
 * Autor: Valentina Lopera Urrego
 */

#ifndef _SYSTEM_H_
#define _SYSTEM_H_

void SystemClock_Config(void); //reloj HSI a 16 MHz, sin PLL
//apaga las interrupciones y se queda en un lazo infinito
void Error_Handler(void);

#endif /* _SYSTEM_H_ */
