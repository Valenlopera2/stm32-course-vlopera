/*
 * mpu6050.c
 * MPU6050: se despierta (arranca dormido), se pone en +-2 g y se leen los
 * registros 0x3B a 0x40. Cada eje son dos bytes, primero el alto, y el
 * valor es un entero con signo de 16 bits: en +-2 g, 16384 cuentas = 1 g.
 *
 *   0x3B ACCEL_XOUT_H   0x3C ACCEL_XOUT_L
 *   0x3D ACCEL_YOUT_H   0x3E ACCEL_YOUT_L
 *   0x3F ACCEL_ZOUT_H   0x40 ACCEL_ZOUT_L
 *
 * Autor: Valentina Lopera Urrego
 */

#include "mpu6050.h" //las funciones publicas de este modulo
#include "i2c1.h"    //el bus I2C compartido

#define MPU_REG_SMPLRT_DIV   0x19U //divisor de la frecuencia de muestreo
#define MPU_REG_CONFIG       0x1AU //filtro pasa bajos digital (DLPF)
#define MPU_REG_ACCEL_CONFIG 0x1CU //escala del acelerometro
#define MPU_REG_ACCEL_XOUT_H 0x3BU //primer registro de los datos
#define MPU_REG_PWR_MGMT_1   0x6BU //manejo de energia, arranca en modo sleep
#define MPU_REG_WHO_AM_I     0x75U //identificacion, siempre vale 0x68
#define MPU_WHO_AM_I_VALUE   0x68U //lo que debe contestar (aunque AD0 este en 1)
#define MPU_LSB_PER_G        16384 //cuentas por g en la escala +-2 g

static bool mpu_present = false; //true si contesto en mpu6050_Init

static bool mpu6050_WriteByte(uint8_t reg, uint8_t value); //Prototipo: escribe un registro

//Despierta el MPU6050 y lo configura: +-2 g, filtro de 44 Hz, reloj del giroscopio X
bool mpu6050_Init(void)
{
	uint8_t who = 0U; //lo que contesta WHO_AM_I

	mpu_present = false; //Hasta demostrar lo contrario
	if (!i2c1_ReadReg(MPU6050_ADDR, MPU_REG_WHO_AM_I, &who, 1U)) //Contesta en 0x69?
	{
		return false; //No esta (revisa AD0 a 3.3 V)
	}
	/* Un MPU6050 original contesta 0x68. No se rechaza otro valor porque
	 * muchos modulos baratos traen clones (0x70, 0x72, 0x98) que tienen los
	 * mismos registros del acelerometro */
	(void)who; //El valor se puede mirar con el depurador (esperado: MPU_WHO_AM_I_VALUE)
	mpu_present = mpu6050_WriteByte(MPU_REG_PWR_MGMT_1, 0x01U)   && //Sale de sleep, reloj = PLL del giroscopio X (mas estable)
	              mpu6050_WriteByte(MPU_REG_CONFIG, 0x03U)       && //DLPF de 44 Hz: quita el ruido de alta frecuencia
	              mpu6050_WriteByte(MPU_REG_SMPLRT_DIV, 0x09U)   && //1 kHz / (1 + 9) = 100 muestras por segundo
	              mpu6050_WriteByte(MPU_REG_ACCEL_CONFIG, 0x00U);   //AFS_SEL = 0: escala de +-2 g
	return mpu_present; //true si todo salio bien
}

//true si mpu6050_Init() lo encontro
bool mpu6050_IsPresent(void)
{
	return mpu_present; //Lo que quedo de mpu6050_Init
}

//Lee los 6 bytes de la aceleracion de una sola vez y los pasa a mg
bool mpu6050_ReadAccel(accel_t *a)
{
	uint8_t raw[6]; //XH XL YH YL ZH ZL
	int16_t counts; //valor crudo de un eje

	if (!mpu_present || !i2c1_ReadReg(MPU6050_ADDR, MPU_REG_ACCEL_XOUT_H, raw, 6U)) //Lee 0x3B a 0x40
	{
		return false; //No contesto
	}
	counts = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);           //Eje X: byte alto y byte bajo
	a->x = (int16_t)(((int32_t)counts * 1000) / MPU_LSB_PER_G);    //Cuentas a mg
	counts = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);           //Eje Y
	a->y = (int16_t)(((int32_t)counts * 1000) / MPU_LSB_PER_G);    //Cuentas a mg
	counts = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);           //Eje Z
	a->z = (int16_t)(((int32_t)counts * 1000) / MPU_LSB_PER_G);    //Cuentas a mg
	return true; //Todo bien
}

//Escribe un solo registro del MPU6050
static bool mpu6050_WriteByte(uint8_t reg, uint8_t value)
{
	return i2c1_WriteReg(MPU6050_ADDR, reg, &value, 1U); //Un byte en el registro reg
}
