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

/* USART2: llego un byte -> HAL_UART_RxCpltCallback */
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
