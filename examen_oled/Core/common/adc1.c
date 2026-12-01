/*
 * adc1.c
 * ADC1 canal 0 (PA0) en modo de una conversion disparada por software, como
 * en hal_simple_adc. La app la llama cada 20 ms (50 muestras por segundo),
 * eso basta para un potenciometro y para graficar en el PC. Una conversion
 * tarda menos de 10 us, entonces esperar con PollForConversion no bloquea.
 * Autor: Valentina Lopera Urrego
 */

#include "stm32f4xx_hal.h" //la libreria HAL de ST (ADC, GPIO)
#include "adc1.h"          //las funciones publicas de este modulo
#include "system.h"        //Error_Handler(), por si algo falla

static ADC_HandleTypeDef hadc1; //handle de ADC1

//ADC1, canal 0, 12 bits, alineado a la derecha, una conversion por disparo de software
void adc1_Init(void)
{
	ADC_ChannelConfTypeDef channel = {0}; //configuracion del canal, en 0 para no dejar basura

	hadc1.Instance                   = ADC1;                       //El periferico es ADC1
	hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;   //16 MHz / 4 = 4 MHz (maximo 36 MHz)
	hadc1.Init.Resolution            = ADC_RESOLUTION_12B;         //12 bits: 0 a 4095
	hadc1.Init.ScanConvMode          = DISABLE;                    //Un solo canal
	hadc1.Init.ContinuousConvMode    = DISABLE;                    //Una conversion y se detiene
	hadc1.Init.DiscontinuousConvMode = DISABLE;                    //No se usa
	hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE; //Sin disparo externo
	hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;         //La arranca el software
	hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;        //Resultado en los bits 11..0
	hadc1.Init.NbrOfConversion       = 1U;                         //Una conversion en la secuencia
	hadc1.Init.DMAContinuousRequests = DISABLE;                    //Sin DMA
	hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;        //Bandera EOC al final de cada conversion
	if (HAL_ADC_Init(&hadc1) != HAL_OK)                            //Aplica la configuracion (llama a HAL_ADC_MspInit)
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}

	channel.Channel      = ADC_CHANNEL_0;           //Canal 0 = PA0
	channel.Rank         = 1U;                      //Primero (y unico) en la secuencia
	channel.SamplingTime = ADC_SAMPLETIME_84CYCLES; //Muestreo largo, mas estable con un potenciometro
	if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) //Configura el canal
	{
		Error_Handler(); //Se atasca aqui a proposito, LD2 no va a parpadear
	}
}

//Arranca una conversion, espera a que termine y devuelve el resultado
uint16_t adc1_Read(void)
{
	uint16_t value = 0U; //resultado, 0 si algo falla

	if (HAL_ADC_Start(&hadc1) == HAL_OK) //Arranca la conversion (SWSTART)
	{
		if (HAL_ADC_PollForConversion(&hadc1, 2U) == HAL_OK) //Espera EOC, maximo 2 ms
		{
			value = (uint16_t)HAL_ADC_GetValue(&hadc1); //Lee el registro DR (tambien baja EOC)
		}
		(void)HAL_ADC_Stop(&hadc1); //Deja el ADC listo para la siguiente
	}
	return value; //0 a 4095
}

//Pasa cuentas a milivoltios: mV = cuentas * 3300 / 4095
uint32_t adc1_ToMillivolts(uint16_t raw)
{
	return ((uint32_t)raw * ADC1_VREF_MV) / ADC1_FULL_SCALE; //Regla de tres
}

//La HAL la llama dentro de HAL_ADC_Init: relojes y pin en modo analogo
void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
	GPIO_InitTypeDef gpio = {0}; //Configuracion del pin, en 0 para no dejar basura

	if (hadc->Instance != ADC1) //No es ADC1? entonces no hace nada
	{
		return; //Sale de la funcion
	}
	__HAL_RCC_ADC1_CLK_ENABLE();  //Reloj de ADC1 (bus APB2)
	__HAL_RCC_GPIOA_CLK_ENABLE(); //Reloj de GPIOA

	gpio.Pin  = GPIO_PIN_0;       //PA0 = A0 del conector Arduino
	gpio.Mode = GPIO_MODE_ANALOG; //Modo analogo: se desconecta la parte digital del pin
	gpio.Pull = GPIO_NOPULL;      //Sin resistencias, cambiarian el voltaje medido
	HAL_GPIO_Init(GPIOA, &gpio);  //Aplica la configuracion
}
