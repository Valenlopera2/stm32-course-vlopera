/*
 * uart2.h
 * USART2 por el ST-LINK: recepcion ping-pong por DMA con la linea IDLE y
 * transmision por DMA (el mismo diseno de la etapa 4 de la tarea 3)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _UART2_H_
#define _UART2_H_

#include <stdint.h> //para los tipos con tamano fijo, como uint8_t y uint16_t

#define UART2_RX_BLOCK_SIZE 32U //tamano de cada bloque de recepcion (A y B)

void     uart2_Init(void);                                    //configura USART2, sus pines y los dos DMA, y arranca la recepcion
uint16_t uart2_Read(uint8_t *dst);                            //copia el siguiente bloque recibido en dst (UART2_RX_BLOCK_SIZE bytes), devuelve cuantos bytes
void     uart2_SendText(const char *text);                    //agrega un string al texto por enviar, vuelve de una
void     uart2_SendBytes(const uint8_t *data, uint16_t len);  //agrega bytes al texto por enviar, vuelve de una
void     uart2_Flush(void);                                   //si el DMA esta libre, empieza a enviar lo que espera
uint16_t uart2_TxFree(void);                                  //cuanto espacio libre queda en el buffer de envio

#endif /* _UART2_H_ */
