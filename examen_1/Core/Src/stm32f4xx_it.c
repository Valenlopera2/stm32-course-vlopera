/*
 * stm32f4xx_it.c
 * Vectores de interrupcion del examen (main.c)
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
 */

#include "stm32f4xx_hal.h" //La HAL: las funciones HAL_..._IRQHandler

/* Handles definidos en main.c. extern dice: "esta variable existe, pero esta en otro archivo" */
extern UART_HandleTypeDef huart2; //Ficha del USART2
extern TIM_HandleTypeDef htim3; //Ficha del TIM3
extern TIM_HandleTypeDef htim4; //Ficha del TIM4
extern SPI_HandleTypeDef hspi1; //Ficha del SPI1
extern DMA_HandleTypeDef hdma_spi1_tx; //DMA de la tira
extern DMA_HandleTypeDef hdma_usart2_rx; //DMA que recibe de CoolTerm
extern DMA_HandleTypeDef hdma_i2c1_rx; //DMA de la captura del MPU6050
extern I2C_HandleTypeDef hi2c1; //Ficha del I2C1
extern DMA_HandleTypeDef hdma_usart2_tx; //DMA que envia a CoolTerm

/* SysTick cada 1 ms: base de tiempo de la HAL (timeouts y HAL_GetTick) */
void SysTick_Handler(void){
	HAL_IncTick(); //Suma 1 al contador de milisegundos de la HAL
}

/* TIM3: periodo de muestreo -> HAL_TIM_PeriodElapsedCallback */
void TIM3_IRQHandler(void){
	HAL_TIM_IRQHandler(&htim3); //La HAL ve que fue la actualizacion del TIM3, la limpia y llama al callback (sample_flag = 1)
}

/* TIM4: blinky -> HAL_TIM_PeriodElapsedCallback */
void TIM4_IRQHandler(void){
	HAL_TIM_IRQHandler(&htim4); //Igual que el TIM3, pero el callback levanta blink_flag
}

/* USART2: linea IDLE (fin de un bloque recibido), fin de transmision y errores */
void USART2_IRQHandler(void){
	HAL_UART_IRQHandler(&huart2); //Si fue IDLE llama a HAL_UARTEx_RxEventCallback; si termino de enviar, a HAL_UART_TxCpltCallback
}

/* DMA2 stream 3 (SPI1_TX): termino el envio a la tira -> HAL_SPI_TxCpltCallback */
void DMA2_Stream3_IRQHandler(void){
	HAL_DMA_IRQHandler(&hdma_spi1_tx); //La HAL limpia las banderas del DMA2 y avisa al SPI
}

/* SPI1: solo errores (por ejemplo overrun, porque no se lee lo que entra por MISO) */
void SPI1_IRQHandler(void){
	HAL_SPI_IRQHandler(&hspi1); //La HAL revisa el error y llama a HAL_SPI_ErrorCallback
}

/* DMA1 stream 5 (USART2_RX): bloque lleno -> HAL_UARTEx_RxEventCallback */
void DMA1_Stream5_IRQHandler(void){
	HAL_DMA_IRQHandler(&hdma_usart2_rx); //Se lleno el bloque de 32 antes de que la linea quedara quieta
}

/* DMA1 stream 6 (USART2_TX): el DMA paso el ultimo byte; la UART avisa el fin con HAL_UART_TxCpltCallback */
void DMA1_Stream6_IRQHandler(void){
	HAL_DMA_IRQHandler(&hdma_usart2_tx); //La HAL limpia las banderas del DMA1 stream 6
}

/* EXTI9_5: PB5 = INT del MPU6050 (un pulso cada 1 ms) -> HAL_GPIO_EXTI_Callback */
void EXTI9_5_IRQHandler(void){
	HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_5); //La HAL revisa EXTI->PR del pin 5, lo limpia y llama al callback
}

/* DMA1 stream 0 (I2C1_RX): llegaron los 6 bytes de la muestra -> HAL_I2C_MemRxCpltCallback */
void DMA1_Stream0_IRQHandler(void){
	HAL_DMA_IRQHandler(&hdma_i2c1_rx); //La HAL termina la lectura y llama al callback que guarda la muestra
}

/* I2C1: eventos de la fase de direccion de la lectura por DMA */
void I2C1_EV_IRQHandler(void){
	HAL_I2C_EV_IRQHandler(&hi2c1); //START, direccion, registro, START repetido: la HAL avanza paso a paso
}

/* I2C1: errores (NACK, error de bus) -> HAL_I2C_ErrorCallback */
void I2C1_ER_IRQHandler(void){
	HAL_I2C_ER_IRQHandler(&hi2c1); //Limpia el error y llama al callback
}
