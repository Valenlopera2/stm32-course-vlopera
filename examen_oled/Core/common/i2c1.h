/*
 * i2c1.h
 * Bus I2C1 compartido: OLED SSD1306 (0x3C), Tiny RTC DS1307 (0x68) y
 * MPU6050 (0x69). PB8 = SCL (D15), PB9 = SDA (D14)
 * Autor: Valentina Lopera Urrego
 */

#ifndef _I2C1_H_
#define _I2C1_H_

#include <stdbool.h> //para poder usar bool, true y false
#include <stdint.h>  //para los tipos con tamano fijo, como uint8_t y uint16_t

#define I2C1_SPEED_HZ 100000U //100 kHz: el DS1307 no garantiza mas

void i2c1_Init(void);                                                          //libera el bus y configura I2C1
bool i2c1_IsReady(uint8_t addr);                                               //true si el dispositivo responde (ACK)
bool i2c1_WriteReg(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len); //escribe len bytes desde el registro reg
bool i2c1_ReadReg(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len);        //lee len bytes desde el registro reg

#endif /* _I2C1_H_ */
