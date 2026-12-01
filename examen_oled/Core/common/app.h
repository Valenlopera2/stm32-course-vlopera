/*
 * app.h
 * La aplicacion del examen: app_Init() y app_Loop() para el main, y las
 * funciones que usan los comandos para cambiar el estado de la app
 * Autor: Valentina Lopera Urrego
 */

#ifndef _APP_H_
#define _APP_H_

#include <stdbool.h> //para poder usar bool, true y false
#include <stdint.h>  //para los tipos con tamano fijo, como uint8_t y uint16_t

//Los dos modos de la pantalla
typedef enum
{
	APP_MODE_CLOCK, //hora y fecha del Tiny RTC
	APP_MODE_ACCEL  //grafica del acelerometro
} app_mode_t;

//Que eje se grafica en el modo acelerometro
typedef enum
{
	APP_AXIS_X,  //solo X
	APP_AXIS_Y,  //solo Y
	APP_AXIS_Z,  //solo Z
	APP_AXIS_ALL //los tres encima
} app_axis_t;

#define APP_LEDS_AUTO (-1) //el brillo de la tira lo pone el potenciometro

void       app_Init(void);                 //se llama una vez, con el reloj y el heartbeat ya funcionando
void       app_Loop(void);                 //se llama siempre desde el while(1) del main
void       app_SetMode(app_mode_t mode);   //cambia el modo de la pantalla
app_mode_t app_GetMode(void);              //modo actual
void       app_SetStream(bool on);         //prende o apaga el envio de muestras al PC
bool       app_GetStream(void);            //true si se estan enviando muestras
void       app_SetAxis(app_axis_t axis);   //eje que se grafica
app_axis_t app_GetAxis(void);              //eje actual
void       app_SetLedLevel(int16_t level); //0 a 100 %, o APP_LEDS_AUTO
int16_t    app_GetLedLevel(void);          //nivel actual de la tira
uint16_t   app_GetLastAdc(void);           //ultima muestra del ADC (0 a 4095)

#endif /* _APP_H_ */
