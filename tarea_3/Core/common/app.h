/*
 * app.h
 * Las dos funciones que toda aplicacion (una por etapa) debe entregar
 * Autor: Valentina Lopera Urrego
 */

#ifndef _APP_H_
#define _APP_H_

//se llama una vez, con el reloj y el heartbeat ya funcionando
void app_Init(void);
void app_Loop(void); //se llama siempre desde el while(1) del main

#endif /* _APP_H_ */
