/*
 * ds1307.c
 * Tiny RTC (DS1307). Los registros 0x00 a 0x06 guardan la hora y la fecha
 * en BCD (cada nibble es un digito decimal, 0x59 = 59):
 *
 *   reg   bit7  bits 6..4        bits 3..0
 *   0x00  CH    decenas seg      unidades seg   CH = 1: oscilador detenido
 *   0x01  0     decenas min      unidades min
 *   0x02  0     12/24 + dec hora unidades hora  bit6 = 0: modo 24 h
 *   0x03  dia de la semana 1..7
 *   0x04  dia del mes 1..31
 *   0x05  mes 1..12
 *   0x06  ano 00..99
 *
 * Un DS1307 nuevo arranca con CH = 1 (el reloj no corre); ds1307_Init() lo
 * pone en 0. El chip necesita 5 V y su pila para no perder la hora.
 * Autor: Valentina Lopera Urrego
 */

#include "ds1307.h" //las funciones publicas de este modulo
#include "stm32f4xx_hal.h" //HAL_I2C_Mem_Read y HAL_I2C_Mem_Write
//   //el bus I2C compartido

#define DS1307_REG_SECONDS 0x00U //primer registro de la hora
#define DS1307_REG_HOURS   0x02U //registro de las horas
#define DS1307_REG_WEEKDAY 0x03U //primer registro de la fecha
#define DS1307_CH_BIT      0x80U //bit 7 de los segundos: Clock Halt

static bool rtc_present = false; //true si contesto en ds1307_Init

static uint8_t ds1307_ToBcd(uint8_t value);   //Prototipo: binario a BCD
static uint8_t ds1307_FromBcd(uint8_t value); //Prototipo: BCD a binario
static uint8_t ds1307_Weekday(uint8_t day, uint8_t month, uint8_t year); //Prototipo: dia de la semana


static I2C_HandleTypeDef *dev_i2c = NULL; //el bus I2C que se configuro en main.c

//Lee len bytes desde el registro reg (HAL quiere la direccion corrida: addr << 1)
static bool dev_Read(uint8_t reg, uint8_t *data, uint16_t len)
{
	return HAL_I2C_Mem_Read(dev_i2c, DS1307_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, data, len, 20U) == HAL_OK; //Timeout de 20 ms
}

//Escribe len bytes a partir del registro reg
static bool dev_Write(uint8_t reg, const uint8_t *data, uint16_t len)
{
	return HAL_I2C_Mem_Write(dev_i2c, DS1307_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 20U) == HAL_OK; //Timeout de 20 ms
}

//Revisa que el DS1307 conteste y arranca el oscilador si estaba detenido
bool ds1307_Init(I2C_HandleTypeDef *hi2c)
{
	dev_i2c = hi2c; //Se guarda el handle del bus
	uint8_t reg[3]; //segundos, minutos y horas

	rtc_present = dev_Read(DS1307_REG_SECONDS, reg, 3U); //Contesta?
	if (!rtc_present) //No contesto?
	{
		return false; //Sin RTC la app sigue, solo muestra --:--
	}
	if ((reg[0] & DS1307_CH_BIT) != 0U) //El oscilador esta detenido (chip nuevo o sin pila)?
	{
		reg[0] &= (uint8_t)~DS1307_CH_BIT;                            //CH = 0, conservando los segundos
		(void)dev_Write(DS1307_REG_SECONDS, reg, 1U); //Arranca el reloj
	}
	if ((reg[2] & 0x40U) != 0U) //Estaba en modo 12 h?
	{
		reg[2] = 0x00U;                                              //Se pasa a 24 h (la hora queda en 00, hay que ponerla)
		(void)dev_Write(DS1307_REG_HOURS, &reg[2], 1U); //Escribe las horas
	}
	return true; //Listo
}

//true si ds1307_Init() lo encontro
bool ds1307_IsPresent(void)
{
	return rtc_present; //Lo que quedo de ds1307_Init
}

//Lee los registros 0x00 a 0x06 de una sola vez y los pasa de BCD a binario
bool ds1307_Read(rtc_time_t *t)
{
	uint8_t reg[7]; //los 7 registros de hora y fecha

	if (!dev_Read(DS1307_REG_SECONDS, reg, 7U)) //Lee los 7 registros seguidos
	{
		return false; //No contesto
	}
	t->seconds = ds1307_FromBcd(reg[0] & 0x7FU); //Sin el bit CH
	t->minutes = ds1307_FromBcd(reg[1] & 0x7FU); //Minutos
	t->hours   = ds1307_FromBcd(reg[2] & 0x3FU); //Modo 24 h: bits 5..0
	t->weekday = reg[3] & 0x07U;                 //1 a 7, no es BCD de dos digitos
	t->day     = ds1307_FromBcd(reg[4] & 0x3FU); //Dia del mes
	t->month   = ds1307_FromBcd(reg[5] & 0x1FU); //Mes
	t->year    = ds1307_FromBcd(reg[6]);         //Ano 00..99
	return true; //Todo bien
}

//Cambia la hora (24 h). Al escribir los segundos con CH = 0 el reloj sigue corriendo
bool ds1307_SetTime(uint8_t hours, uint8_t minutes, uint8_t seconds)
{
	uint8_t reg[3]; //segundos, minutos y horas en BCD

	if ((hours > 23U) || (minutes > 59U) || (seconds > 59U)) //Fuera de rango?
	{
		return false; //No se escribe nada
	}
	reg[0] = ds1307_ToBcd(seconds); //CH queda en 0
	reg[1] = ds1307_ToBcd(minutes); //Minutos
	reg[2] = ds1307_ToBcd(hours);   //bit 6 en 0 = modo 24 h
	return dev_Write(DS1307_REG_SECONDS, reg, 3U); //Escribe 0x00, 0x01 y 0x02 seguidos
}

//Cambia la fecha y calcula el dia de la semana
bool ds1307_SetDate(uint8_t day, uint8_t month, uint8_t year)
{
	uint8_t reg[4]; //dia de la semana, dia, mes y ano

	if ((day < 1U) || (day > 31U) || (month < 1U) || (month > 12U) || (year > 99U)) //Fuera de rango?
	{
		return false; //No se escribe nada
	}
	reg[0] = ds1307_Weekday(day, month, year); //1 = lunes ... 7 = domingo
	reg[1] = ds1307_ToBcd(day);                //Dia
	reg[2] = ds1307_ToBcd(month);              //Mes
	reg[3] = ds1307_ToBcd(year);               //Ano
	return dev_Write(DS1307_REG_WEEKDAY, reg, 4U); //Escribe 0x03 a 0x06 seguidos
}

//Binario a BCD: 59 -> 0x59
static uint8_t ds1307_ToBcd(uint8_t value)
{
	return (uint8_t)(((value / 10U) << 4) | (value % 10U)); //Decenas en el nibble alto, unidades en el bajo
}

//BCD a binario: 0x59 -> 59
static uint8_t ds1307_FromBcd(uint8_t value)
{
	return (uint8_t)(((value >> 4) * 10U) + (value & 0x0FU)); //Decenas por 10 mas unidades
}

/* Dia de la semana con el metodo de Sakamoto, para anos 2000 a 2099.
 * Devuelve 1 = lunes ... 7 = domingo */
static uint8_t ds1307_Weekday(uint8_t day, uint8_t month, uint8_t year)
{
	static const uint8_t offset[12] = {0U, 3U, 2U, 5U, 0U, 3U, 5U, 1U, 4U, 6U, 2U, 4U}; //Tabla del metodo
	uint32_t y = 2000U + year; //Ano completo
	uint32_t w;                //0 = domingo ... 6 = sabado

	if (month < 3U) //Enero y febrero cuentan como meses del ano anterior
	{
		y--; //Un ano menos
	}
	w = (y + (y / 4U) - (y / 100U) + (y / 400U) + offset[month - 1U] + day) % 7U; //Formula de Sakamoto
	return (w == 0U) ? 7U : (uint8_t)w; //Domingo pasa de 0 a 7
}
