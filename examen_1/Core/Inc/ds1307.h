/*
 * ds1307.h
 * Reloj de tiempo real DS1307 del modulo Tiny RTC, por I2C (direccion 0x68)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _DS1307_H_
#define _DS1307_H_

#include <stdbool.h> //para poder usar bool, true y false
#include "stm32f4xx_hal.h" //para I2C_HandleTypeDef
#include <stdint.h>  //para los tipos con tamano fijo, como uint8_t

#define DS1307_ADDR 0x68U //direccion de 7 bits, fija en el chip

//Hora y fecha ya en binario (no en BCD)
typedef struct
{
	uint8_t seconds; //0 a 59
	uint8_t minutes; //0 a 59
	uint8_t hours;   //0 a 23 (siempre en 24 h, aunque el chip este en modo 12 h)
	uint8_t weekday; //1 = lunes ... 7 = domingo
	uint8_t day;     //1 a 31
	uint8_t month;   //1 a 12
	uint8_t year;    //0 a 99 (20xx)
} rtc_time_t;

bool ds1307_Init(I2C_HandleTypeDef *hi2c);                                              //revisa que responda y arranca el oscilador si estaba detenido
bool ds1307_IsPresent(void);                                         //true si ds1307_Init() lo encontro
bool ds1307_Read(rtc_time_t *t);                                     //lee los 7 registros de hora y fecha
bool ds1307_SetTime(uint8_t hours, uint8_t minutes, uint8_t seconds); //cambia solo la hora
bool ds1307_SetDate(uint8_t day, uint8_t month, uint8_t year);        //cambia solo la fecha (y calcula el dia de la semana)
bool ds1307_SetMode12(bool mode12);                                  //pasa el chip a 12 h (AM/PM) o 24 h sin cambiar la hora
bool ds1307_Is12h(void);                                             //true si el chip esta en modo 12 h
bool ds1307_ReadRam(uint8_t offset, uint8_t *data, uint8_t len);      //lee de la RAM del chip (56 bytes, la respalda la pila)
bool ds1307_WriteRam(uint8_t offset, const uint8_t *data, uint8_t len); //escribe en la RAM del chip

#endif /* _DS1307_H_ */
