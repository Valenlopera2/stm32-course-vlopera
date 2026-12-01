/*
 * mpu6050.h
 * Acelerometro del MPU6050 (modulo GY-521) por I2C
 * Autor: Valentina Lopera Urrego
 */

#ifndef _MPU6050_H_
#define _MPU6050_H_

#include <stdbool.h> //para poder usar bool, true y false
#include "stm32f4xx_hal.h" //para I2C_HandleTypeDef
#include <stdint.h>  //para los tipos con tamano fijo, como int16_t

/* El MPU6050 contesta en 0x68 con AD0 en GND y en 0x69 con AD0 a 3.3 V.
 * Como el Tiny RTC esta en otro bus (I2C2), las dos sirven: mpu6050_Init()
 * prueba 0x68 y despues 0x69 */
#define MPU6050_ADDR_LOW  0x68U //AD0 en GND (o suelto: el GY-521 trae resistencia a GND)
#define MPU6050_ADDR_HIGH 0x69U //AD0 a 3.3 V
#define MPU6050_LSB_PER_G 16384 //cuentas por g en la escala de +-2 g

//Aceleracion en los tres ejes, en mili-g (1000 = 1 g)
typedef struct
{
	int16_t x; //eje X en mg
	int16_t y; //eje Y en mg
	int16_t z; //eje Z en mg
} accel_t;

bool mpu6050_Init(I2C_HandleTypeDef *hi2c);             //lo despierta y lo configura: +-2 g, 1 kHz, INT de dato listo
bool mpu6050_IsPresent(void);        //true si mpu6050_Init() lo encontro
uint8_t mpu6050_GetAddr(void);       //direccion en la que contesto (0x68 o 0x69)
bool mpu6050_ReadAccel(accel_t *a);  //lee los tres ejes y los pasa a mg (bloqueante)
bool mpu6050_ReadRawDMA(uint8_t *raw6); //arranca la lectura de XH XL YH YL ZH ZL por DMA (no espera)

#endif /* _MPU6050_H_ */
