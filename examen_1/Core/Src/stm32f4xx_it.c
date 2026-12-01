/*
 * stm32f4xx_it.c
 * Vectores de interrupcion del examen (main.c)
 *
 * Los nombres deben coincidir exactamente con la tabla de vectores de
 * startup_stm32f411xx.S. Si este archivo no se compila, el arranque usa
 * Default_Handler (un ciclo infinito) y el programa se cuelga con el primer
 * SysTick. Cada vector le pasa el control a la HAL, que baja la bandera y
 * llama al callback (los callbacks estan en main.c).
 */

#include "stm32f4xx_hal.h"

/* Handles definidos en main.c */
extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern SPI_HandleTypeDef hspi1;
extern DMA_HandleTypeDef hdma_spi1_tx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_i2c1_rx;
extern I2C_HandleTypeDef hi2c1;
extern DMA_HandleTypeDef hdma_usart2_tx;

/* SysTick cada 1 ms: base de tiempo de la HAL (timeouts y HAL_GetTick) */
void SysTick_Handler(void){
	HAL_IncTick();
}

/* TIM3: periodo de muestreo -> HAL_TIM_PeriodElapsedCallback */
void TIM3_IRQHandler(void){
	HAL_TIM_IRQHandler(&htim3);
}

/* TIM4: blinky -> HAL_TIM_PeriodElapsedCallback */
void TIM4_IRQHandler(void){
	HAL_TIM_IRQHandler(&htim4);
}

/* USART2: linea IDLE (fin de un bloque recibido), fin de transmision y errores */
void USART2_IRQHandler(void){
	HAL_UART_IRQHandler(&huart2);
}

/* DMA2 stream 3 (SPI1_TX): termino el envio a la tira -> HAL_SPI_TxCpltCallback */
void DMA2_Stream3_IRQHandler(void){
	HAL_DMA_IRQHandler(&hdma_spi1_tx);
}

/* SPI1: solo errores (por ejemplo overrun, porque no se lee lo que entra por MISO) */
void SPI1_IRQHandler(void){
	HAL_SPI_IRQHandler(&hspi1);
}

/* DMA1 stream 5 (USART2_RX): bloque lleno -> HAL_UARTEx_RxEventCallback */
void DMA1_Stream5_IRQHandler(void){
	HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* DMA1 stream 6 (USART2_TX): el DMA paso el ultimo byte; la UART avisa el fin con HAL_UART_TxCpltCallback */
void DMA1_Stream6_IRQHandler(void){
	HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

/* EXTI9_5: PB5 = INT del MPU6050 (un pulso cada 1 ms) -> HAL_GPIO_EXTI_Callback */
void EXTI9_5_IRQHandler(void){
	HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_5);
}

/* DMA1 stream 0 (I2C1_RX): llegaron los 6 bytes de la muestra -> HAL_I2C_MemRxCpltCallback */
void DMA1_Stream0_IRQHandler(void){
	HAL_DMA_IRQHandler(&hdma_i2c1_rx);
}

/* I2C1: eventos de la fase de direccion de la lectura por DMA */
void I2C1_EV_IRQHandler(void){
	HAL_I2C_EV_IRQHandler(&hi2c1);
}

/* I2C1: errores (NACK, error de bus) -> HAL_I2C_ErrorCallback */
void I2C1_ER_IRQHandler(void){
	HAL_I2C_ER_IRQHandler(&hi2c1);
}
