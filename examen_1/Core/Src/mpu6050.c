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
#include "stm32f4xx_hal.h" //HAL_I2C_Mem_Read y HAL_I2C_Mem_Write
//    //el bus I2C compartido

#define MPU_REG_SMPLRT_DIV   0x19U //divisor de la frecuencia de muestreo
#define MPU_REG_CONFIG       0x1AU //filtro pasa bajos digital (DLPF)
#define MPU_REG_ACCEL_CONFIG 0x1CU //escala del acelerometro
#define MPU_REG_INT_PIN_CFG  0x37U //configuracion del pin INT
#define MPU_REG_INT_ENABLE   0x38U //que eventos generan interrupcion
#define MPU_REG_ACCEL_XOUT_H 0x3BU //primer registro de los datos
#define MPU_REG_PWR_MGMT_1   0x6BU //manejo de energia, arranca en modo sleep
#define MPU_REG_WHO_AM_I     0x75U //identificacion, siempre vale 0x68
#define MPU_WHO_AM_I_VALUE   0x68U //lo que debe contestar (aunque AD0 este en 1)
#define MPU_LSB_PER_G        16384 //cuentas por g en la escala +-2 g

static bool mpu_present = false; //true si contesto en mpu6050_Init

static bool mpu6050_WriteByte(uint8_t reg, uint8_t value); //Prototipo: escribe un registro


static I2C_HandleTypeDef *dev_i2c = NULL; //el bus I2C que se configuro en main.c
static uint8_t mpu_addr = MPU6050_ADDR_LOW; //direccion en la que contesto (0x68 o 0x69)

//Lee len bytes desde el registro reg (HAL quiere la direccion corrida: addr << 1)
static bool dev_Read(uint8_t reg, uint8_t *data, uint16_t len)
{
	return HAL_I2C_Mem_Read(dev_i2c, (uint16_t) (mpu_addr << 1), reg, I2C_MEMADD_SIZE_8BIT, data, len, 20U) == HAL_OK; //Timeout de 20 ms
}

//Escribe len bytes a partir del registro reg
static bool dev_Write(uint8_t reg, const uint8_t *data, uint16_t len)
{
	return HAL_I2C_Mem_Write(dev_i2c, (uint16_t) (mpu_addr << 1), reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 20U) == HAL_OK; //Timeout de 20 ms
}

//Despierta el MPU6050 y lo configura: +-2 g, filtro de 44 Hz, reloj del giroscopio X
bool mpu6050_Init(I2C_HandleTypeDef *hi2c)
{
	uint8_t who = 0U; //lo que contesta WHO_AM_I

	dev_i2c = hi2c; //Se guarda el handle del bus

	mpu_present = false; //Hasta demostrar lo contrario
	mpu_addr = MPU6050_ADDR_LOW; //Primero 0x68 (AD0 en GND)
	if (!dev_Read(MPU_REG_WHO_AM_I, &who, 1U))
	{
		mpu_addr = MPU6050_ADDR_HIGH; //Si no, 0x69 (AD0 a 3.3 V)
		if (!dev_Read(MPU_REG_WHO_AM_I, &who, 1U))
		{
			return false; //No contesta en ninguna de las dos: revisa VCC, GND, SDA y SCL
		}
	}
	/* Un MPU6050 original contesta 0x68. No se rechaza otro valor porque
	 * muchos modulos baratos traen clones (0x70, 0x72, 0x98) que tienen los
	 * mismos registros del acelerometro */
	(void)who; //El valor se puede mirar con el depurador (esperado: MPU_WHO_AM_I_VALUE)
	/* Muestreo a 1 kHz con interrupcion "dato listo" en el pin INT:
	 *   Sample rate = 1 kHz / (1 + SMPLRT_DIV) = 1 kHz / 1 = 1 kHz (con el DLPF encendido la base es 1 kHz)
	 *   DLPF = 1: el acelerometro deja pasar hasta 184 Hz, suficiente para senales de 10 a 100 Hz
	 *   INT_PIN_CFG = 0x00: INT activo en alto, push-pull, pulso de 50 us en cada muestra
	 *   INT_ENABLE = 0x01: DATA_RDY_EN, un pulso en INT cada vez que hay una muestra nueva (cada 1 ms) */
	mpu_present = mpu6050_WriteByte(MPU_REG_PWR_MGMT_1, 0x01U)   && //Sale de sleep, reloj = PLL del giroscopio X (mas estable)
	              mpu6050_WriteByte(MPU_REG_CONFIG, 0x01U)       && //DLPF de 184 Hz
	              mpu6050_WriteByte(MPU_REG_SMPLRT_DIV, 0x00U)   && //1 kHz / (1 + 0) = 1000 muestras por segundo
	              mpu6050_WriteByte(MPU_REG_ACCEL_CONFIG, 0x00U) && //AFS_SEL = 0: escala de +-2 g (16384 cuentas = 1 g)
	              mpu6050_WriteByte(MPU_REG_INT_PIN_CFG, 0x00U)  && //INT: alto activo, push-pull, pulso de 50 us
	              mpu6050_WriteByte(MPU_REG_INT_ENABLE, 0x01U);     //Interrupcion de dato listo
	return mpu_present; //true si todo salio bien
}

//true si mpu6050_Init() lo encontro
bool mpu6050_IsPresent(void)
{
	return mpu_present; //Lo que quedo de mpu6050_Init
}

//Direccion en la que contesto el MPU6050 (0x68 o 0x69)
uint8_t mpu6050_GetAddr(void)
{
	return mpu_addr;
}

//Lee los 6 bytes de la aceleracion de una sola vez y los pasa a mg
bool mpu6050_ReadAccel(accel_t *a)
{
	uint8_t raw[6]; //XH XL YH YL ZH ZL
	int16_t counts; //valor crudo de un eje

	if (!mpu_present || !dev_Read(MPU_REG_ACCEL_XOUT_H, raw, 6U)) //Lee 0x3B a 0x40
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

/* Arranca la lectura de los 6 bytes de aceleracion (0x3B a 0x40) por DMA y vuelve de una.
 * Al terminar, la HAL llama a HAL_I2C_MemRxCpltCallback (en main.c) */
bool mpu6050_ReadRawDMA(uint8_t *raw6)
{
	return HAL_I2C_Mem_Read_DMA(dev_i2c, (uint16_t) (mpu_addr << 1), MPU_REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
	                            raw6, 6U) == HAL_OK;
}

//Escribe un solo registro del MPU6050
static bool mpu6050_WriteByte(uint8_t reg, uint8_t value)
{
	return dev_Write(reg, &value, 1U); //Un byte en el registro reg
}
