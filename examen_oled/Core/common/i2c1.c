/*
 * i2c1.c
 * Bus I2C1 en PB8 (SCL) y PB9 (SDA), AF4, a 100 kHz, en modo bloqueante.
 * Los tres dispositivos del examen cuelgan del mismo bus, cada uno con su
 * direccion de 7 bits. La HAL quiere la direccion corrida un bit a la
 * izquierda (el bit 0 es lectura/escritura), por eso se usa (addr << 1).
 * Antes de configurar I2C1 se "libera" el bus: si el micro se reinicio en
 * mitad de una lectura, un esclavo puede quedarse sosteniendo SDA en bajo y
 * la HAL veria el bus siempre ocupado (BUSY). Con 9 pulsos de SCL el esclavo
 * termina su byte y suelta la linea.
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h" //la libreria HAL de ST (I2C, GPIO)
#include "i2c1.h"          //las funciones publicas de este modulo
#include "system.h"        //Error_Handler(), por si algo falla

#define I2C1_PORT     GPIOB      //puerto de los dos pines
#define I2C1_SCL_PIN  GPIO_PIN_8 //PB8 = SCL (D15 del conector Arduino)
#define I2C1_SDA_PIN  GPIO_PIN_9 //PB9 = SDA (D14 del conector Arduino)
#define I2C1_TIMEOUT  20U        //ms maximos por transaccion, una pagina del OLED tarda unos 12 ms

static I2C_HandleTypeDef hi2c1; //handle de I2C1

static void i2c1_BusRecovery(void); //Prototipo: 9 pulsos de SCL para soltar el bus
static void i2c1_Config(void);      //Prototipo: llena el handle y llama a HAL_I2C_Init
static void i2c1_CheckError(void);  //Prototipo: si el bus quedo trabado, lo reinicia

//Libera el bus y configura I2C1
void i2c1_Init(void)
{
	i2c1_BusRecovery(); //Primero se suelta el bus por si un esclavo quedo trabado
	i2c1_Config();      //Despues se configura el periferico
}

//true si el dispositivo con direccion addr contesta ACK
bool i2c1_IsReady(uint8_t addr)
{
	return HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2U, I2C1_TIMEOUT) == HAL_OK; //2 intentos
}

/* Escribe len bytes a partir del registro reg. Para el OLED reg es el byte
 * de control (0x00 comandos, 0x40 datos) */
bool i2c1_WriteReg(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len)
{
	if (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(addr << 1), reg, I2C_MEMADD_SIZE_8BIT, //Escribe en el registro reg
	                      (uint8_t *)data, len, I2C1_TIMEOUT) != HAL_OK)
	{
		i2c1_CheckError(); //Revisa si hay que reiniciar el bus
		return false;      //Avisa que fallo
	}
	return true; //Todo bien
}

//Lee len bytes a partir del registro reg
bool i2c1_ReadReg(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
	if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addr << 1), reg, I2C_MEMADD_SIZE_8BIT, //Lee desde el registro reg
	                     data, len, I2C1_TIMEOUT) != HAL_OK)
	{
		i2c1_CheckError(); //Revisa si hay que reiniciar el bus
		return false;      //Avisa que fallo
	}
	return true; //Todo bien
}

//Llena el handle de I2C1 y llama a HAL_I2C_Init(), que llama a HAL_I2C_MspInit()
static void i2c1_Config(void)
{
	hi2c1.Instance             = I2C1;                    //El periferico es I2C1
	hi2c1.Init.ClockSpeed      = I2C1_SPEED_HZ;           //100 kHz, modo estandar
	hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;         //Solo importa en modo rapido (400 kHz)
	hi2c1.Init.OwnAddress1     = 0U;                      //Somos maestro, no necesitamos direccion propia
	hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT; //Direcciones de 7 bits
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE; //Sin segunda direccion
	hi2c1.Init.OwnAddress2     = 0U;                      //No se usa
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE; //Sin llamada general
	hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;   //Los esclavos pueden estirar el reloj
	if (HAL_I2C_Init(&hi2c1) != HAL_OK)                   //Aplica la configuracion
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
}

/* Si la HAL reporta un error de bus (no un simple NACK), el periferico se
 * reinicia completo. Un NACK solo significa que el dispositivo no esta */
static void i2c1_CheckError(void)
{
	uint32_t error = HAL_I2C_GetError(&hi2c1); //Codigo del ultimo error

	if ((error & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO | HAL_I2C_ERROR_TIMEOUT)) != 0U) //Error de bus o timeout?
	{
		(void)HAL_I2C_DeInit(&hi2c1); //Apaga el periferico (llama a HAL_I2C_MspDeInit)
		i2c1_Init();                  //Libera el bus y vuelve a configurar
	}
}

/* Pone PB8 y PB9 como salidas open-drain y da 9 pulsos en SCL con SDA
 * suelta, luego genera un STOP (SDA sube mientras SCL esta en alto) */
static void i2c1_BusRecovery(void)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura
	uint8_t i;                   //Contador de pulsos

	__HAL_RCC_GPIOB_CLK_ENABLE(); //Reloj de GPIOB

	/* Configurando PB8 y PB9 como GPIO open-drain, en alto (soltados) */
	HAL_GPIO_WritePin(I2C1_PORT, I2C1_SCL_PIN | I2C1_SDA_PIN, GPIO_PIN_SET); //Primero en alto para no generar flancos
	gpio.Pin   = I2C1_SCL_PIN | I2C1_SDA_PIN; //Los dos pines del bus
	gpio.Mode  = GPIO_MODE_OUTPUT_OD;         //Open-drain: solo puede bajar la linea
	gpio.Pull  = GPIO_PULLUP;                 //Pull-up interno, ayuda a los de los modulos
	gpio.Speed = GPIO_SPEED_FREQ_LOW;         //Velocidad baja
	HAL_GPIO_Init(I2C1_PORT, &gpio);          //Aplica la configuracion

	for (i = 0U; i < 9U; i++) //9 pulsos de reloj, el esclavo termina su byte
	{
		HAL_GPIO_WritePin(I2C1_PORT, I2C1_SCL_PIN, GPIO_PIN_RESET); //SCL abajo
		HAL_Delay(1U);                                              //Espera 1 ms (mucho mas lento que 100 kHz, no importa)
		HAL_GPIO_WritePin(I2C1_PORT, I2C1_SCL_PIN, GPIO_PIN_SET);   //SCL arriba
		HAL_Delay(1U);                                              //Espera 1 ms
	}

	/* Condicion de STOP: SDA baja y sube mientras SCL esta en alto */
	HAL_GPIO_WritePin(I2C1_PORT, I2C1_SDA_PIN, GPIO_PIN_RESET); //SDA abajo
	HAL_Delay(1U);                                              //Espera 1 ms
	HAL_GPIO_WritePin(I2C1_PORT, I2C1_SDA_PIN, GPIO_PIN_SET);   //SDA arriba con SCL arriba = STOP
	HAL_Delay(1U);                                              //Espera 1 ms
}

/* La HAL la llama dentro de HAL_I2C_Init: relojes y pines en funcion alterna */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura

	if (hi2c->Instance != I2C1) //No es I2C1? entonces no hace nada
	{
		return; //Sale de la funcion
	}

	__HAL_RCC_GPIOB_CLK_ENABLE(); //Reloj de GPIOB (los pines)
	__HAL_RCC_I2C1_CLK_ENABLE();  //Reloj de I2C1 (bus APB1)

	/* Configurando PB8 y PB9 en funcion alterna 4 (I2C1), open-drain */
	gpio.Pin       = I2C1_SCL_PIN | I2C1_SDA_PIN; //SCL y SDA
	gpio.Mode      = GPIO_MODE_AF_OD;             //I2C siempre es open-drain, nadie empuja a 1
	gpio.Pull      = GPIO_PULLUP;                 //Pull-up interno (debil, ~40 kOhm), los modulos traen los suyos
	gpio.Speed     = GPIO_SPEED_FREQ_HIGH;        //Velocidad alta, flancos limpios
	gpio.Alternate = GPIO_AF4_I2C1;               //Funcion alterna 4: I2C1
	HAL_GPIO_Init(I2C1_PORT, &gpio);              //Aplica la configuracion

	__HAL_RCC_I2C1_FORCE_RESET();   //Reset del periferico, por si quedo en un estado raro
	__HAL_RCC_I2C1_RELEASE_RESET(); //Se suelta el reset
}

//La HAL la llama dentro de HAL_I2C_DeInit: apaga el reloj de I2C1
void HAL_I2C_MspDeInit(I2C_HandleTypeDef *hi2c)
{
	if (hi2c->Instance == I2C1) //Es I2C1?
	{
		__HAL_RCC_I2C1_CLK_DISABLE(); //Apaga el reloj de I2C1
	}
}
