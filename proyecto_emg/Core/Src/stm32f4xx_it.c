/*
 * stm32f4xx_it.c
 * Vectores de interrupcion del proyecto EMG (main.c)
 *
 * Aqui estan las "puertas" de cada timbre. Cuando suena una interrupcion, el micro deja lo
 * que estaba haciendo en el while y salta a la funcion de este archivo que tiene el nombre
 * de esa interrupcion. Cada una solo llama a la HAL; la HAL revisa que paso, limpia el aviso
 * del periferico (para que no siga sonando) y llama al callback que esta en main.c. Al
 * terminar el callback, el micro vuelve exactamente a donde iba en el while.
 *
 *   timbre -> vector de este archivo -> HAL_..._IRQHandler -> callback en main.c -> vuelve al while
 *
 * Los nombres deben coincidir exactamente con la tabla de vectores de
 * startup_stm32f411xx.S. Si este archivo no se compila, el arranque usa
 * Default_Handler (un ciclo infinito) y el programa se cuelga con el primer
 * SysTick.
 *
 * El I2C1 (pantalla) NO tiene vectores: se usa solo con funciones bloqueantes con timeout.
 * El TIM2 tampoco: no interrumpe, solo dispara el ADC por hardware (TRGO).
 */

#include "stm32f4xx_hal.h" //La HAL: las funciones HAL_..._IRQHandler

/* Handles definidos en main.c. extern dice: "esta variable existe, pero esta en otro archivo" */
extern UART_HandleTypeDef huart2; //Ficha del USART2
extern ADC_HandleTypeDef hadc1; //Ficha del ADC1 (EMG)
extern DMA_HandleTypeDef hdma_adc1; //DMA que copia las muestras del ADC1
extern TIM_HandleTypeDef htim3; //Ficha del TIM3
extern TIM_HandleTypeDef htim4; //Ficha del TIM4
extern SPI_HandleTypeDef hspi1; //Ficha del SPI1
extern DMA_HandleTypeDef hdma_spi1_tx; //DMA de la tira
extern DMA_HandleTypeDef hdma_usart2_rx; //DMA que recibe de CoolTerm
extern DMA_HandleTypeDef hdma_usart2_tx; //DMA que envia a CoolTerm

/* SysTick cada 1 ms: base de tiempo de la HAL (timeouts y HAL_GetTick) */
void SysTick_Handler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_IncTick(); //Suma 1 al contador de milisegundos de la HAL [Interrupcion: dentro de la interrupcion]
}

/* DMA2 stream 0 (ADC1): se lleno la mitad o todo el buffer de muestras ->
 * HAL_ADC_ConvHalfCpltCallback o HAL_ADC_ConvCpltCallback */
void DMA2_Stream0_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_DMA_IRQHandler(&hdma_adc1); //La HAL limpia las banderas del DMA2 stream 0 y avisa cual mitad esta lista [Puntero: &hdma_adc1 = le paso la direccion de hdma_adc1, no una copia | Interrupcion: dentro de la interrupcion]
}

/* ADC: solo el error de overrun (una muestra nueva llego antes de que el DMA se llevara la anterior) */
void ADC_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_ADC_IRQHandler(&hadc1); //La HAL limpia el overrun y llama a HAL_ADC_ErrorCallback [Puntero: &hadc1 = le paso la direccion de hadc1, no una copia | Interrupcion: dentro de la interrupcion]
}

/* EXTI0: SW del joystick en PB0 -> HAL_GPIO_EXTI_Callback */
void EXTI0_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0); //Mira el bit 0 de EXTI->PR, lo limpia y llama al callback [Interrupcion: dentro de la interrupcion]
}

/* EXTI15_10: boton azul B1 en PC13 (las lineas 10 a 15 comparten vector) -> HAL_GPIO_EXTI_Callback */
void EXTI15_10_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13); //Mira el bit 13 de EXTI->PR, lo limpia y llama al callback [Interrupcion: dentro de la interrupcion]
}

/* TIM3: tick de la aplicacion (20 ms) -> HAL_TIM_PeriodElapsedCallback */
void TIM3_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_TIM_IRQHandler(&htim3); //La HAL ve que fue la actualizacion del TIM3, la limpia y llama al callback (tick_flag = 1) [Puntero: &htim3 = le paso la direccion de htim3, no una copia | Interrupcion: dentro de la interrupcion]
}

/* TIM4: blinky -> HAL_TIM_PeriodElapsedCallback */
void TIM4_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_TIM_IRQHandler(&htim4); //Igual que el TIM3, pero el callback levanta blink_flag [Puntero: &htim4 = le paso la direccion de htim4, no una copia | Interrupcion: dentro de la interrupcion]
}

/* USART2: linea IDLE (fin de un bloque recibido), fin de transmision y errores */
void USART2_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_UART_IRQHandler(&huart2); //Si fue IDLE llama a HAL_UARTEx_RxEventCallback; si termino de enviar, a HAL_UART_TxCpltCallback [Puntero: &huart2 = le paso la direccion de huart2, no una copia | Interrupcion: dentro de la interrupcion]
}

/* DMA2 stream 3 (SPI1_TX): termino el envio a la tira -> HAL_SPI_TxCpltCallback */
void DMA2_Stream3_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_DMA_IRQHandler(&hdma_spi1_tx); //La HAL limpia las banderas del DMA2 y avisa al SPI [Puntero: &hdma_spi1_tx = le paso la direccion de hdma_spi1_tx, no una copia | Interrupcion: dentro de la interrupcion]
}

/* SPI1: solo errores (por ejemplo overrun, porque no se lee lo que entra por MISO) */
void SPI1_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_SPI_IRQHandler(&hspi1); //La HAL revisa el error y llama a HAL_SPI_ErrorCallback [Puntero: &hspi1 = le paso la direccion de hspi1, no una copia | Interrupcion: dentro de la interrupcion]
}

/* DMA1 stream 5 (USART2_RX): bloque lleno -> HAL_UARTEx_RxEventCallback */
void DMA1_Stream5_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_DMA_IRQHandler(&hdma_usart2_rx); //Se lleno el bloque de 32 antes de que la linea quedara quieta [Puntero: &hdma_usart2_rx = le paso la direccion de hdma_usart2_rx, no una copia | Interrupcion: dentro de la interrupcion]
}

/* DMA1 stream 6 (USART2_TX): el DMA paso el ultimo byte; la UART avisa el fin con HAL_UART_TxCpltCallback */
void DMA1_Stream6_IRQHandler(void){ //[Interrupcion: vector, aqui salta el micro cuando suena esta interrupcion]
	HAL_DMA_IRQHandler(&hdma_usart2_tx); //La HAL limpia las banderas del DMA1 stream 6 [Puntero: &hdma_usart2_tx = le paso la direccion de hdma_usart2_tx, no una copia | Interrupcion: dentro de la interrupcion]
}
