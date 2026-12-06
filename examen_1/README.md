# examen_1 — Examen Taller V 2026-S2

**Valentina Lopera Urrego**

Nucleo-F411RE a 100 MHz con librerías HAL, organizado como una máquina de estados (FSM) en `main.c`. Las interrupciones solo levantan banderas; el `while(1)` las revisa y hace el trabajo. La UART, la captura del acelerómetro y la tira LED usan DMA.

- **Sensor:** acelerómetro MPU6050, muestreado a 1 kHz con su pin de interrupción.
- **Elemento de salida:** tira WS2812B de 4 LEDs, manejada con SPI + DMA.
- **Display:** OLED SSD1306 0.96" 128×64 (I2C).
- **Reloj:** Tiny RTC DS1307 con pila CR2032 (I2C).

## Conexiones

| Módulo | Pin del módulo | Nucleo | Notas |
|---|---|---|---|
| OLED SSD1306 (0x3C) | VCC / GND / SCL / SDA | 3V3 / GND / PB6 / PB7 | I2C1 a 400 kHz |
| MPU6050 (0x69) | VCC / GND / SCL / SDA | 3V3 / GND / PB6 / PB7 | I2C1, compartido con la OLED |
| | INT | PB5 | EXTI5, flanco de subida, 1 kHz |
| | AD0 | 3V3 | dirección 0x69 |
| Tiny RTC DS1307 (0x68) | VCC / GND / SCL / SDA | 5V / GND / PB10 / PB9 | I2C2 a 100 kHz; PB10 y PB9 toleran 5 V |
| Tira WS2812B (4 LEDs) | DIN | PA7 (D11) | SPI1 MOSI con DMA |
| | +5V / GND | 5V (con un diodo en serie) / GND | el diodo baja VDD para que el "1" de 3.3 V alcance |
| Osciloscopio | punta / tierra | PA8 / GND | MCO1 |
| LED de estado | — | PH1 (en la placa) | blink de 250 ms con TIM4 |
| Terminal | — | PA2 / PA3 | USART2 por el USB del ST-Link |

## Relojes

- HSI 16 MHz → PLL: /8 × 100 /2 = **100 MHz** (SYSCLK y AHB).
- APB1 /2 = 50 MHz (USART2, I2C1, I2C2; TIM3 y TIM4 reciben 100 MHz).
- APB2 /1 = 100 MHz (SPI1 /16 = 6.25 MHz).
- Flash con 3 estados de espera, regulador en escala 1.
- LSE (cristal de 32.768 kHz de la Nucleo) encendido para el MCO1.

## Comandos (CoolTerm 115200 8N1, *Local Echo* apagado)

| Grupo | Comando | Qué hace |
|---|---|---|
| General | `help` | Lista de comandos |
| | `info` | Relojes, módulos encontrados, hora y estado |
| | `scan` | Direcciones que contestan en I2C1 y en I2C2 |
| | `mode clock\|accel\|led` | Qué muestra la pantalla |
| MCO1 (PA8) | `mco` | Fuente y divisor actuales |
| | `mco hsi\|lse\|pll` | Señal que sale por PA8 |
| | `mco div 1..5` | Preescaler del MCO1 |
| Tiny RTC | `rtc` | Lee fecha y hora |
| | `rtc check` | Lee, espera 1.5 s y vuelve a leer: verifica que el oscilador corre |
| | `rtc 12h\|24h` | Formato de la hora, guardado en el propio DS1307 |
| | `rtc fecha dmy\|mdy\|ymd\|texto` | Formato de la fecha |
| | `rtc set HH:MM:SS DD/MM/AA` | Pone la hora y la fecha a mano (ej: `rtc set 14:05:00 06/12/26`) |
| Acelerómetro | `accel` | Una lectura de X, Y, Z en m/s² |
| | `accel capture` | 512 muestras por eje a 1 kHz (INT del MPU) en `int16_t cap_x/y/z[512]` |
| | `accel dump` | Envía las 512 muestras `x,y,z` en m/s² (CoolTerm: View → Chart) |
| | `axis x\|y\|z\|all` | Eje que grafica la OLED |
| | `zero` / `zero off` | Fija la posición actual como cero / vuelve a las medidas reales |
| Tira LED | `led red\|green\|blue\|white\|rainbow\|off` | Color o modo de la tira |
| | `led axis x\|y\|z` | Un LED se mueve con la inclinación de ese eje (X rojo, Y verde, Z azul) |
| | `led seconds` | Cada LED es un cuarto de minuto del Tiny RTC |
| | `bright 0..100` | Brillo en % |

## Pantallas

- `mode clock`: hora, día de la semana y fecha del Tiny RTC.
- `mode accel`: valores en m/s² y gráfica de las últimas 128 muestras.
- `mode led`: un cuadro por LED (lleno = encendido), letra del color, brillo y modo de la tira.

## Archivos

| Archivo | Contenido |
|---|---|
| `Core/Src/main.c` | FSM, comandos, inicialización del hardware y callbacks |
| `Core/Src/stm32f4xx_it.c` | Vectores de interrupción |
| `Core/Src/oled.c` + `font5x7.c` | Driver de la OLED (framebuffer de 1024 bytes) y la fuente |
| `Core/Src/mpu6050.c` | Driver del acelerómetro |
| `Core/Src/ds1307.c` | Driver del Tiny RTC (registros en BCD) |
| `Core/Src/ws2812.c` | Driver de la tira (cada bit del LED = un byte de SPI) |
| `Drivers/STM32F4xx_HAL_Driver/Src` | Fuentes de la HAL que usa el proyecto |
