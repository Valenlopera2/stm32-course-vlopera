/*
 * app.h
 * Las dos funciones que toda aplicacion (una por etapa) debe entregar
 * Autor: Valentina Lopera Urrego
 */

#ifndef _APP_H_
#define _APP_H_

void app_Init(void); /* se llama una vez, con el reloj y el heartbeat ya activos */
void app_Loop(void); /* se llama para siempre desde el while(1) del main */

#endif /* _APP_H_ */
