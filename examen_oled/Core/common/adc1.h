/*
 * adc1.h
 * Senal analoga en PA0 (A0, ADC1 canal 0), por ejemplo un potenciometro
 * Autor: Valentina Lopera Urrego
 */

#ifndef _ADC1_H_
#define _ADC1_H_

#include <stdint.h> //para los tipos con tamano fijo, como uint16_t

#define ADC1_FULL_SCALE 4095U //resultado mas grande de 12 bits
#define ADC1_VREF_MV    3300U //VREF+ = 3.3 V en la Nucleo

void     adc1_Init(void);                  //ADC1 canal 0, 12 bits, una conversion por llamada
uint16_t adc1_Read(void);                  //convierte una vez y devuelve 0 a 4095
uint32_t adc1_ToMillivolts(uint16_t raw);  //cuentas a mV

#endif /* _ADC1_H_ */
