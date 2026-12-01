/*
 * mpu6050.h
 * Acelerometro del MPU6050 (modulo GY-521) por I2C
 * Autor: Valentina Lopera Urrego
 */

#ifndef _MPU6050_H_
#define _MPU6050_H_

#include <stdbool.h> //para poder usar bool, true y false
#include <stdint.h>  //para los tipos con tamano fijo, como int16_t

/* El MPU6050 contesta en 0x68 con AD0 en GND y en 0x69 con AD0 a 3.3 V.
 * El DS1307 del Tiny RTC ya usa 0x68 y no se puede cambiar, entonces el pin
 * AD0 del GY-521 TIENE que ir a 3.3 V */
#define MPU6050_ADDR 0x69U

//Aceleracion en los tres ejes, en mili-g (1000 = 1 g)
typedef struct
{
	int16_t x; //eje X en mg
	int16_t y; //eje Y en mg
	int16_t z; //eje Z en mg
} accel_t;

bool mpu6050_Init(void);             //lo despierta y lo configura en +-2 g, false si no responde
bool mpu6050_IsPresent(void);        //true si mpu6050_Init() lo encontro
bool mpu6050_ReadAccel(accel_t *a);  //lee los tres ejes y los pasa a mg

#endif /* _MPU6050_H_ */
