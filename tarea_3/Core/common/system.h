/*
 * system.h
 * Reloj del sistema y trampa de errores
 * Autor: Valentina Lopera Urrego
 */

#ifndef _SYSTEM_H_
#define _SYSTEM_H_

void SystemClock_Config(void);
void Error_Handler(void); /* apaga las interrupciones y se queda en un lazo infinito */

#endif /* _SYSTEM_H_ */
