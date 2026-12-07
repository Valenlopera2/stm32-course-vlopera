/*
 * mpu6050.c
 * Valentina Lopera Urrego
 *
 * Driver del acelerometro MPU6050 (modulo GY-521) por I2C1.
 *
 * QUE HACE:
 *   - Busca el MPU6050 en 0x68 (AD0 en GND) y si no contesta, en 0x69 (AD0 a 3.3 V).
 *     Asi el codigo funciona con el pin AD0 en cualquier posicion.
 *   - Lo despierta (arranca dormido) y lo configura: +-2 g, muestreo de 1 kHz,
 *     filtro pasa bajos de 184 Hz e interrupcion de "dato listo" en el pin INT (PB5).
 *   - Lee los 6 bytes de la aceleracion (registros 0x3B a 0x40), con espera o por DMA.
 *
 * COMO SE GUARDAN LOS DATOS EN EL CHIP:
 *   Cada eje son dos bytes, primero el alto y luego el bajo. Juntos forman un
 *   entero con signo de 16 bits. En la escala de +-2 g, 16384 cuentas = 1 g.
 *
 *   0x3B ACCEL_XOUT_H   0x3C ACCEL_XOUT_L
 *   0x3D ACCEL_YOUT_H   0x3E ACCEL_YOUT_L
 *   0x3F ACCEL_ZOUT_H   0x40 ACCEL_ZOUT_L
 *
 * COMO SE LE HABLA (I2C):
 *   Para leer: START, direccion del MPU + escribir, numero del registro, START otra vez,
 *   direccion + leer, y el MPU va mandando los bytes desde ese registro hacia adelante.
 *   La HAL hace todo eso con HAL_I2C_Mem_Read; solo le digo el registro y cuantos bytes.
 *   La HAL pide la direccion corrida un bit a la izquierda (addr << 1), porque el
 *   bit 0 del byte que va por el cable es el de leer (1) o escribir (0).
 */

#include "mpu6050.h" //Las funciones publicas de este modulo y las direcciones 0x68 y 0x69
#include "stm32f4xx_hal.h" //La HAL: HAL_I2C_Mem_Read, HAL_I2C_Mem_Write y HAL_I2C_Mem_Read_DMA

#define MPU_REG_SMPLRT_DIV   0x19U //Registro del divisor de la frecuencia de muestreo
#define MPU_REG_CONFIG       0x1AU //Registro del filtro pasa bajos digital (DLPF)
#define MPU_REG_ACCEL_CONFIG 0x1CU //Registro de la escala del acelerometro (+-2, 4, 8 o 16 g)
#define MPU_REG_INT_PIN_CFG  0x37U //Registro de como se comporta el pin INT
#define MPU_REG_INT_ENABLE   0x38U //Registro de que eventos activan el pin INT
#define MPU_REG_ACCEL_XOUT_H 0x3BU //Primer registro de los datos: byte alto del eje X
#define MPU_REG_PWR_MGMT_1   0x6BU //Registro de energia: el MPU arranca en modo dormido (sleep)
#define MPU_REG_WHO_AM_I     0x75U //Registro de identificacion ("quien soy")
#define MPU_WHO_AM_I_VALUE   0x68U //Lo que contesta un MPU6050 original (aunque AD0 este en 1)
#define MPU_LSB_PER_G        16384 //Cuentas que equivalen a 1 g en la escala de +-2 g

static bool mpu_present = false; //true si el MPU contesto en mpu6050_Init; static = solo se ve en este archivo

static bool mpu6050_WriteByte(uint8_t reg, uint8_t value); //Prototipo: escribe un solo registro (la funcion esta al final)


static I2C_HandleTypeDef *dev_i2c = NULL; //El bus I2C que me pasa main.c (&hi2c1). [Puntero: guarda la direccion de hi2c1, no una copia; NULL = todavia no tiene]
static uint8_t mpu_addr = MPU6050_ADDR_LOW; //La direccion en la que contesto el MPU (0x68 o 0x69); arranca en 0x68

/* dev_Read: lee len bytes seguidos empezando en el registro reg y los deja en data.
 * Espera hasta que termine (maximo 20 ms). Devuelve true si el MPU contesto */
static bool dev_Read(uint8_t reg, uint8_t *data, uint16_t len) //[Puntero: data = direccion del arreglo donde quedan los bytes leidos]
{
	return HAL_I2C_Mem_Read(dev_i2c, (uint16_t) (mpu_addr << 1), reg, I2C_MEMADD_SIZE_8BIT, data, len, 20U) == HAL_OK; //Lee por I2C: bus, direccion corrida, registro de 8 bits, destino, cantidad y 20 ms maximo. [Puntero: dev_i2c y data son direcciones]
}

/* dev_Write: escribe len bytes seguidos empezando en el registro reg.
 * Espera hasta que termine (maximo 20 ms). Devuelve true si el MPU contesto */
static bool dev_Write(uint8_t reg, const uint8_t *data, uint16_t len) //[Puntero: data = direccion de los bytes que voy a mandar; const = no los cambio]
{
	return HAL_I2C_Mem_Write(dev_i2c, (uint16_t) (mpu_addr << 1), reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 20U) == HAL_OK; //Escribe por I2C; (uint8_t *) le quita el const porque la HAL lo pide asi. [Puntero: dev_i2c y data son direcciones]
}

/* mpu6050_Init: busca el MPU (primero 0x68, luego 0x69), lo despierta y lo configura:
 * +-2 g, filtro de 184 Hz, muestreo de 1 kHz e interrupcion de dato listo.
 * main.c le pasa &hi2c1. Devuelve true si todo salio bien */
bool mpu6050_Init(I2C_HandleTypeDef *hi2c) //[Puntero: hi2c = direccion de la ficha del bus I2C1]
{
	uint8_t who = 0U; //Aqui queda lo que contesta el registro WHO_AM_I

	dev_i2c = hi2c; //Guardo la direccion del bus para usarla en todas las lecturas. [Puntero: copio la direccion, no la ficha]

	mpu_present = false; //Supongo que no esta hasta que conteste
	mpu_addr = MPU6050_ADDR_LOW; //Primero pruebo 0x68 (AD0 en GND)
	if (!dev_Read(MPU_REG_WHO_AM_I, &who, 1U)) //Le pido 1 byte del registro WHO_AM_I; si nadie contesta en 0x68... [Puntero: &who = le paso donde guardar la respuesta]
	{
		mpu_addr = MPU6050_ADDR_HIGH; //...pruebo 0x69 (AD0 a 3.3 V, como esta en mi montaje)
		if (!dev_Read(MPU_REG_WHO_AM_I, &who, 1U)) //Pregunto otra vez, ahora en 0x69. [Puntero: &who]
		{
			return false; //No contesto en ninguna de las dos: revisar VCC, GND, SDA (PB7) y SCL (PB6)
		}
	}
	/* Un MPU6050 original contesta 0x68. No se rechaza otro valor porque
	 * muchos modulos baratos traen clones (0x70, 0x72, 0x98) que tienen los
	 * mismos registros del acelerometro */
	(void)who; //No uso el valor; el (void) le dice al compilador que es a proposito (se puede mirar con el depurador)
	/* Configuracion para muestrear a 1 kHz con interrupcion de "dato listo" en el pin INT:
	 *   Frecuencia de muestreo = 1 kHz / (1 + SMPLRT_DIV) = 1 kHz / 1 = 1 kHz (con el filtro encendido la base es 1 kHz)
	 *   CONFIG = 1: el filtro deja pasar hasta 184 Hz y quita el ruido mas rapido
	 *   INT_PIN_CFG = 0x00: INT activo en alto, push-pull, pulso de 50 us en cada muestra
	 *   INT_ENABLE = 0x01: un pulso en INT cada vez que hay una muestra nueva (cada 1 ms)
	 * Cada escritura se encadena con &&: si una falla, las siguientes no se hacen y mpu_present queda en false */
	mpu_present = mpu6050_WriteByte(MPU_REG_PWR_MGMT_1, 0x01U)   && //Lo despierta y usa como reloj el del giroscopio X (mas estable que el interno)
	              mpu6050_WriteByte(MPU_REG_CONFIG, 0x01U)       && //Filtro pasa bajos de 184 Hz
	              mpu6050_WriteByte(MPU_REG_SMPLRT_DIV, 0x00U)   && //1 kHz / (1 + 0) = 1000 muestras por segundo
	              mpu6050_WriteByte(MPU_REG_ACCEL_CONFIG, 0x00U) && //Escala de +-2 g (16384 cuentas = 1 g)
	              mpu6050_WriteByte(MPU_REG_INT_PIN_CFG, 0x00U)  && //Pin INT: activo en alto, push-pull, pulso de 50 us
	              mpu6050_WriteByte(MPU_REG_INT_ENABLE, 0x01U);     //[Interrupcion: activa el aviso de dato listo; el pin INT llega a PB5 y dispara la EXTI5 del micro]
	return mpu_present; //true si todas las escrituras salieron bien
}

/* mpu6050_IsPresent: dice si mpu6050_Init encontro el MPU. La usa main.c para el comando scan */
bool mpu6050_IsPresent(void)
{
	return mpu_present; //Lo que quedo guardado en mpu6050_Init
}

/* mpu6050_GetAddr: devuelve la direccion en la que contesto el MPU (0x68 o 0x69) para mostrarla */
uint8_t mpu6050_GetAddr(void)
{
	return mpu_addr; //La que encontro mpu6050_Init
}

/* mpu6050_ReadAccel: lee los 6 bytes de la aceleracion de una vez (esperando) y los pasa a mg
 * (milesimas de g). main.c despues los pasa a m/s2. Devuelve true si el MPU contesto */
bool mpu6050_ReadAccel(accel_t *a) //[Puntero: a = direccion de la variable de main.c donde dejo x, y, z]
{
	uint8_t raw[6]; //Los 6 bytes tal como llegan: XH XL YH YL ZH ZL
	int16_t counts; //El valor de un eje ya armado, con signo

	if (!mpu_present || !dev_Read(MPU_REG_ACCEL_XOUT_H, raw, 6U)) //Si no esta o no contesta... (lee 0x3B a 0x40 seguidos). [Puntero: raw = direccion del primer byte del arreglo]
	{
		return false; //...no hay dato
	}
	counts = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);           //Eje X: byte alto corrido 8 posiciones + byte bajo = 16 bits con signo
	a->x = (int16_t)(((int32_t)counts * 1000) / MPU_LSB_PER_G);    //Cuentas a mg (x 1000 / 16384). [Puntero: a->x = el campo x de la variable a la que apunta a]
	counts = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);           //Eje Y: igual que X
	a->y = (int16_t)(((int32_t)counts * 1000) / MPU_LSB_PER_G);    //Cuentas a mg. [Puntero: a->y]
	counts = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);           //Eje Z: igual que X
	a->z = (int16_t)(((int32_t)counts * 1000) / MPU_LSB_PER_G);    //Cuentas a mg. [Puntero: a->z]
	return true; //Dato listo en *a
}

/* mpu6050_ReadRawDMA: arranca la lectura de los 6 bytes (0x3B a 0x40) por DMA y vuelve de una,
 * sin esperar. El DMA1 Stream0 los copia a raw6 sin usar la CPU. Al terminar, la HAL llama
 * a HAL_I2C_MemRxCpltCallback en main.c. La uso cuando el pin INT avisa que hay dato */
bool mpu6050_ReadRawDMA(uint8_t *raw6) //[Puntero: raw6 = direccion del arreglo de 6 bytes donde el DMA deja los datos]
{
	return HAL_I2C_Mem_Read_DMA(dev_i2c, (uint16_t) (mpu_addr << 1), MPU_REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT, //[Interrupcion: cuando el DMA termina, su interrupcion lleva a HAL_I2C_MemRxCpltCallback] [Puntero: dev_i2c y raw6]
	                            raw6, 6U) == HAL_OK; //Destino y cantidad; true si el DMA arranco
}

/* mpu6050_WriteByte: escribe un solo registro del MPU (la usa mpu6050_Init) */
static bool mpu6050_WriteByte(uint8_t reg, uint8_t value)
{
	return dev_Write(reg, &value, 1U); //Un byte en el registro reg. [Puntero: &value = la direccion de value, porque dev_Write pide una direccion]
}
