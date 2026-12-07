/*
 * ds1307.c
 * Valentina Lopera Urrego
 *
 * Driver del reloj DS1307 del modulo Tiny RTC por I2C2 (direccion 0x68, 100 kHz).
 *
 * COMO GUARDA LA HORA:
 *   Los registros 0x00 a 0x06 guardan la hora y la fecha en BCD: cada mitad del
 *   byte (4 bits) es una cifra decimal. Por ejemplo 59 segundos se guarda como 0x59.
 *
 *   reg   bit7  bits 6..4        bits 3..0
 *   0x00  CH    decenas seg      unidades seg   CH = 1: oscilador detenido
 *   0x01  0     decenas min      unidades min
 *   0x02  0     12/24 + dec hora unidades hora  bit6 = 0: modo 24 h, bit6 = 1: modo 12 h
 *                                                (en 12 h: bit5 = 1 PM, bits 4..0 = hora 1..12 en BCD)
 *   0x03  dia de la semana 1..7
 *   0x04  dia del mes 1..31
 *   0x05  mes 1..12
 *   0x06  ano 00..99
 *   0x08 a 0x3F: 56 bytes de RAM libre (la pila tambien la mantiene)
 *
 * Un DS1307 nuevo arranca con CH = 1 (el reloj no corre); ds1307_Init lo pone en 0.
 * El chip se alimenta con 5 V y tiene una pila para no perder la hora sin la Nucleo.
 */

#include "ds1307.h" //Las funciones publicas de este modulo, el tipo rtc_time_t y la direccion 0x68
#include "stm32f4xx_hal.h" //La HAL: HAL_I2C_Mem_Read y HAL_I2C_Mem_Write

#define DS1307_REG_SECONDS 0x00U //Primer registro de la hora (segundos)
#define DS1307_REG_HOURS   0x02U //Registro de las horas (tiene el bit de 12/24 h)
#define DS1307_REG_WEEKDAY 0x03U //Primer registro de la fecha (dia de la semana)
#define DS1307_CH_BIT      0x80U //Bit 7 de los segundos: Clock Halt (1 = reloj detenido)
#define DS1307_REG_RAM     0x08U //Primer byte de la RAM del chip (0x08 a 0x3F)
#define DS1307_RAM_SIZE    56U   //Bytes de RAM que tiene

static bool rtc_present = false; //true si el DS1307 contesto en ds1307_Init
static bool rtc_mode12 = false;  //true si el chip esta en modo 12 h (bit 6 del registro 0x02)

static uint8_t ds1307_ToBcd(uint8_t value);   //Prototipo: numero normal a BCD
static uint8_t ds1307_FromBcd(uint8_t value); //Prototipo: BCD a numero normal
static uint8_t ds1307_Weekday(uint8_t day, uint8_t month, uint8_t year); //Prototipo: calcula el dia de la semana
static uint8_t ds1307_HoursToReg(uint8_t hours24, bool mode12); //Prototipo: hora 0..23 al formato del registro 0x02
static uint8_t ds1307_RegToHours(uint8_t reg);                  //Prototipo: registro 0x02 a hora 0..23


static I2C_HandleTypeDef *dev_i2c = NULL; //El bus I2C que me pasa main.c (&hi2c2). [Puntero: guarda la direccion de hi2c2; NULL = todavia no tiene]

/* dev_Read: lee len bytes seguidos empezando en el registro reg y los deja en data.
 * Espera hasta que termine (maximo 20 ms). Devuelve true si el chip contesto */
static bool dev_Read(uint8_t reg, uint8_t *data, uint16_t len) //[Puntero: data = direccion del arreglo donde quedan los bytes]
{
	return HAL_I2C_Mem_Read(dev_i2c, DS1307_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, data, len, 20U) == HAL_OK; //Lee por I2C: bus, 0x68 corrida (0xD0), registro, destino, cantidad, 20 ms. [Puntero: dev_i2c y data]
}

/* dev_Write: escribe len bytes seguidos empezando en el registro reg */
static bool dev_Write(uint8_t reg, const uint8_t *data, uint16_t len) //[Puntero: data = direccion de los bytes que mando; const = no los cambio]
{
	return HAL_I2C_Mem_Write(dev_i2c, DS1307_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 20U) == HAL_OK; //Escribe por I2C; (uint8_t *) quita el const porque la HAL lo pide asi. [Puntero: dev_i2c y data]
}

/* ds1307_Init: revisa que el DS1307 conteste y arranca el reloj si estaba detenido.
 * main.c le pasa &hi2c2. Devuelve true si lo encontro */
bool ds1307_Init(I2C_HandleTypeDef *hi2c) //[Puntero: hi2c = direccion de la ficha del bus I2C2]
{
	uint8_t reg[3]; //Segundos, minutos y horas tal como estan en el chip

	dev_i2c = hi2c; //Guardo la direccion del bus. [Puntero: copio la direccion]

	rtc_present = dev_Read(DS1307_REG_SECONDS, reg, 3U); //Leo los registros 0x00, 0x01 y 0x02; si contesta, el chip esta. [Puntero: reg = direccion del arreglo]
	if (!rtc_present) //No contesto?
	{
		return false; //Sin RTC el programa sigue, solo muestra --:--
	}
	if ((reg[0] & DS1307_CH_BIT) != 0U) //El bit CH esta en 1 (chip nuevo o sin pila: el reloj no corre)?
	{
		reg[0] &= (uint8_t)~DS1307_CH_BIT;                            //Pongo CH en 0 sin cambiar los segundos
		(void)dev_Write(DS1307_REG_SECONDS, reg, 1U); //Lo escribo: el reloj arranca. [Puntero: reg]
	}
	rtc_mode12 = (reg[2] & 0x40U) != 0U; //Leo el bit 6 de las horas: respeto el modo (12 o 24 h) en que este el chip
	return true; //Listo
}

/* ds1307_IsPresent: dice si ds1307_Init encontro el chip. La usa main.c */
bool ds1307_IsPresent(void)
{
	return rtc_present; //Lo que quedo guardado en ds1307_Init
}

/* ds1307_Read: lee los 7 registros (0x00 a 0x06) de una vez, los pasa de BCD a numeros
 * normales y los deja en *t. Devuelve true si el chip contesto */
bool ds1307_Read(rtc_time_t *t) //[Puntero: t = direccion de la variable de main.c donde dejo la hora]
{
	uint8_t reg[7]; //Los 7 registros de hora y fecha

	if (!dev_Read(DS1307_REG_SECONDS, reg, 7U)) //Lee los 7 registros seguidos; si no contesta... [Puntero: reg]
	{
		return false; //...no hay hora
	}
	t->seconds = ds1307_FromBcd(reg[0] & 0x7FU); //Segundos, quitando el bit CH (& 0x7F). [Puntero: t->seconds = campo de la variable a la que apunta t]
	t->minutes = ds1307_FromBcd(reg[1] & 0x7FU); //Minutos. [Puntero: t->minutes]
	t->hours   = ds1307_RegToHours(reg[2]);      //Horas: este en 12 o en 24 h, siempre entrego 0..23. [Puntero: t->hours]
	rtc_mode12 = (reg[2] & 0x40U) != 0U;         //Actualizo el modo con lo que diga el chip
	t->weekday = reg[3] & 0x07U;                 //Dia de la semana 1 a 7 (es una sola cifra, no hace falta convertir). [Puntero: t->weekday]
	t->day     = ds1307_FromBcd(reg[4] & 0x3FU); //Dia del mes. [Puntero: t->day]
	t->month   = ds1307_FromBcd(reg[5] & 0x1FU); //Mes. [Puntero: t->month]
	t->year    = ds1307_FromBcd(reg[6]);         //Ano 00..99. [Puntero: t->year]
	return true; //Hora lista en *t
}

/* ds1307_SetTime: cambia la hora. Se da en 24 h y se guarda en el modo en que este el chip.
 * Como CH queda en 0, el reloj sigue corriendo. La usan rtc_Init y el comando rtc set */
bool ds1307_SetTime(uint8_t hours, uint8_t minutes, uint8_t seconds)
{
	uint8_t reg[3]; //Segundos, minutos y horas en BCD

	if ((hours > 23U) || (minutes > 59U) || (seconds > 59U)) //Algun valor fuera de rango?
	{
		return false; //No escribo nada
	}
	reg[0] = ds1307_ToBcd(seconds); //Segundos en BCD (el bit CH queda en 0)
	reg[1] = ds1307_ToBcd(minutes); //Minutos en BCD
	reg[2] = ds1307_HoursToReg(hours, rtc_mode12); //Horas en el formato del chip (12 o 24 h)
	return dev_Write(DS1307_REG_SECONDS, reg, 3U); //Escribe 0x00, 0x01 y 0x02 seguidos. [Puntero: reg]
}

/* ds1307_SetDate: cambia la fecha y calcula solo el dia de la semana */
bool ds1307_SetDate(uint8_t day, uint8_t month, uint8_t year)
{
	uint8_t reg[4]; //Dia de la semana, dia, mes y ano

	if ((day < 1U) || (day > 31U) || (month < 1U) || (month > 12U) || (year > 99U)) //Algun valor fuera de rango?
	{
		return false; //No escribo nada
	}
	reg[0] = ds1307_Weekday(day, month, year); //1 = lunes ... 7 = domingo
	reg[1] = ds1307_ToBcd(day);                //Dia en BCD
	reg[2] = ds1307_ToBcd(month);              //Mes en BCD
	reg[3] = ds1307_ToBcd(year);               //Ano en BCD
	return dev_Write(DS1307_REG_WEEKDAY, reg, 4U); //Escribe 0x03 a 0x06 seguidos. [Puntero: reg]
}

/* ds1307_SetMode12: cambia el chip a 12 h o a 24 h sin cambiar la hora. Lee el registro de
 * horas, lo pasa a 0..23 y lo vuelve a escribir en el otro formato. Solo toca el registro
 * 0x02, el reloj no se detiene. La usa el comando rtc 12h | rtc 24h */
bool ds1307_SetMode12(bool mode12)
{
	uint8_t reg; //El registro de horas

	if (!dev_Read(DS1307_REG_HOURS, &reg, 1U)) //Leo el registro 0x02; si no contesta... [Puntero: &reg = donde guardar el byte]
	{
		return false; //...no hago nada
	}
	reg = ds1307_HoursToReg(ds1307_RegToHours(reg), mode12); //Misma hora, otro formato
	if (!dev_Write(DS1307_REG_HOURS, &reg, 1U)) //Lo escribo de vuelta; si falla... [Puntero: &reg]
	{
		return false; //...aviso
	}
	rtc_mode12 = mode12; //Recuerdo el modo nuevo
	return true; //Listo
}

/* ds1307_ReadRam: lee len bytes de la RAM del chip desde offset (0 a 55). La pila la mantiene
 * igual que la hora. rtc_Init la usa para leer la marca del programa cargado */
bool ds1307_ReadRam(uint8_t offset, uint8_t *data, uint8_t len) //[Puntero: data = donde dejo los bytes leidos]
{
	if (((uint16_t)offset + len) > DS1307_RAM_SIZE) //Se saldria de los 56 bytes?
	{
		return false; //No leo
	}
	return dev_Read((uint8_t)(DS1307_REG_RAM + offset), data, len); //La RAM empieza en el registro 0x08. [Puntero: data]
}

/* ds1307_WriteRam: escribe len bytes en la RAM del chip desde offset (0 a 55).
 * rtc_Init la usa para guardar la marca del programa nuevo */
bool ds1307_WriteRam(uint8_t offset, const uint8_t *data, uint8_t len) //[Puntero: data = direccion de los bytes a guardar]
{
	if (((uint16_t)offset + len) > DS1307_RAM_SIZE) //Se saldria de los 56 bytes?
	{
		return false; //No escribo
	}
	return dev_Write((uint8_t)(DS1307_REG_RAM + offset), data, len); //Desde el registro 0x08 + offset. [Puntero: data]
}

/* ds1307_Is12h: dice si el chip esta en modo 12 h (para mostrar AM/PM) */
bool ds1307_Is12h(void)
{
	return rtc_mode12; //El ultimo modo leido o escrito
}

/* ds1307_HoursToReg: pasa una hora 0..23 al formato del registro 0x02:
 *   24 h: la hora en BCD con el bit 6 en 0
 *   12 h: bit 6 en 1, bit 5 = PM, y la hora 1..12 en BCD (0 h = 12 AM, 12 h = 12 PM) */
static uint8_t ds1307_HoursToReg(uint8_t hours24, bool mode12)
{
	uint8_t h12; //La hora en formato 1..12

	if (!mode12) //Modo 24 h?
	{
		return ds1307_ToBcd(hours24); //Solo se pasa a BCD
	}
	h12 = (uint8_t)(hours24 % 12U); //0..11 (el residuo de dividir entre 12)
	if (h12 == 0U) //Las 0 y las 12...
	{
		h12 = 12U; //...se escriben como 12
	}
	return (uint8_t)(0x40U | ((hours24 >= 12U) ? 0x20U : 0x00U) | ds1307_ToBcd(h12)); //Bit 6 (modo 12 h) + bit 5 si es PM + la hora en BCD
}

/* ds1307_RegToHours: pasa el registro 0x02 (en 12 o 24 h) a una hora 0..23 */
static uint8_t ds1307_RegToHours(uint8_t reg)
{
	uint8_t h12; //La hora en formato 1..12

	if ((reg & 0x40U) == 0U) //Bit 6 en 0: modo 24 h
	{
		return ds1307_FromBcd(reg & 0x3FU); //Quita los bits de arriba y pasa de BCD
	}
	h12 = ds1307_FromBcd(reg & 0x1FU); //Modo 12 h: la hora 1..12 esta en los bits 4..0
	return (uint8_t)((h12 % 12U) + (((reg & 0x20U) != 0U) ? 12U : 0U)); //Si el bit 5 (PM) esta en 1 se suman 12. 12 AM -> 0, 12 PM -> 12
}

/* ds1307_ToBcd: numero normal a BCD. Ejemplo: 59 -> 0x59 */
static uint8_t ds1307_ToBcd(uint8_t value)
{
	return (uint8_t)(((value / 10U) << 4) | (value % 10U)); //Las decenas van en los 4 bits de arriba y las unidades en los 4 de abajo
}

/* ds1307_FromBcd: BCD a numero normal. Ejemplo: 0x59 -> 59 */
static uint8_t ds1307_FromBcd(uint8_t value)
{
	return (uint8_t)(((value >> 4) * 10U) + (value & 0x0FU)); //Decenas (4 bits de arriba) x 10 + unidades (4 bits de abajo)
}

/* ds1307_Weekday: calcula el dia de la semana con el metodo de Sakamoto (anos 2000 a 2099).
 * Devuelve 1 = lunes ... 7 = domingo */
static uint8_t ds1307_Weekday(uint8_t day, uint8_t month, uint8_t year)
{
	static const uint8_t offset[12] = {0U, 3U, 2U, 5U, 0U, 3U, 5U, 1U, 4U, 6U, 2U, 4U}; //Tabla fija del metodo, un valor por mes
	uint32_t y = 2000U + year; //Ano completo (26 -> 2026)
	uint32_t w;                //Resultado: 0 = domingo ... 6 = sabado

	if (month < 3U) //Enero y febrero cuentan como meses del ano anterior
	{
		y--; //Un ano menos
	}
	w = (y + (y / 4U) - (y / 100U) + (y / 400U) + offset[month - 1U] + day) % 7U; //Formula de Sakamoto (tiene en cuenta los bisiestos)
	return (w == 0U) ? 7U : (uint8_t)w; //El domingo pasa de 0 a 7
}
