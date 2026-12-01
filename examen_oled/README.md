# Práctica examen Taller V — OLED + Tiny RTC + MPU6050 + WS2812B + ADC (HAL)

Mismo esquema de la tarea 3: `main.c` igual (HAL_Init → SystemClock_Config → heartbeat_Init → app_Init → `while(1) app_Loop()`), la terminal con DMA ping-pong y el parser de comandos. Todo lo nuevo está en `Core/app/app.c` y los drivers en `Core/common/`.

## Conexiones (Nucleo-F411RE)

| Señal | Pin Nucleo | Conector Arduino | Va a |
|---|---|---|---|
| I2C1 SCL | PB8 | D15 | SCL de OLED, Tiny RTC y GY-521 |
| I2C1 SDA | PB9 | D14 | SDA de OLED, Tiny RTC y GY-521 |
| SPI1 MOSI | PA7 | D11 | DIN de la tira WS2812B (con 330 Ω en serie) |
| ADC1 canal 0 | PA0 | A0 | cursor del potenciómetro (extremos a 3.3 V y GND) |
| USART2 | PA2 / PA3 | — | ST-LINK (cable USB) |
| LD2 heartbeat | PA5 | D13 | LED de la placa |

| Dispositivo | Dirección I2C | Alimentación | Ojo |
|---|---|---|---|
| OLED SSD1306 128x64 | 0x3C | 3.3 V | |
| Tiny RTC DS1307 | 0x68 (EEPROM en 0x50) | **5 V** | Con 3.3 V el DS1307 no arranca |
| MPU6050 (GY-521) | **0x69** | 3.3 V o 5 V (trae regulador) | **AD0 a 3.3 V**: en 0x68 choca con el RTC |
| Tira WS2812B | — | 5 V | GND común con la Nucleo |

- PB8 y PB9 toleran 5 V, así que las pull-ups del Tiny RTC (a 5 V) no dañan la Nucleo.
- Si la tira no responde bien con 3.3 V en DIN: aliméntala un poco por debajo de 5 V (p. ej. con un diodo en serie, ~4.3 V) o usa un level shifter (74AHCT125).
- El brillo de la tira está limitado a 128/255 (`LED_MAX_LEVEL` en `app.c`). Con 8 LEDs no hay problema desde el pin 5V de la Nucleo; con muchos LEDs usa una fuente aparte.
- `WS2812_LED_COUNT` (en `ws2812.h`) es la cantidad de LEDs: cámbialo por los de tu tira.

## Comandos (CoolTerm 115200 8N1, terminan con Enter)

| Comando | Qué hace |
|---|---|
| `help` | lista los comandos |
| `info` | modo, qué dispositivos contestaron, stream, ADC en mV, uptime |
| `mode clock` / `mode accel` / `mode` | modo hora / modo acelerómetro / alterna |
| `time 14:35:00` | pone la hora del Tiny RTC |
| `date 27/11/26` | pone la fecha (también `27/11/2026`); el día de la semana se calcula solo |
| `stream on` / `stream off` | manda `$,ms,adc,ax_mg,ay_mg,az_mg` 50 veces por segundo |
| `axis x` / `y` / `z` / `all` | eje que se grafica en la OLED |
| `leds auto` / `leds 0..100` | brillo de la tira: potenciómetro o fijo |
| `blink <ms>` | periodo del heartbeat (igual que en la tarea 3) |

## Graficar en el PC

```bash
pip install pyserial matplotlib      # en Linux Mint: pip install --user ... o en un venv
python3 tools/plot_serial.py         # cierra CoolTerm antes: el puerto es de un solo programa
python3 tools/plot_serial.py --csv datos.csv   # además guarda las muestras
```

El script manda `stream on` al abrir y `stream off` al cerrar, grafica el ADC en voltios y los tres ejes en g (últimos 10 s), y tiene botones para cambiar de modo.

## Qué hace cada modo

- **Modo hora**: `HH:MM:SS` grande, día de la semana y fecha. La tira se va llenando de azul con los segundos y el LED del segundo actual va en blanco (rojo si el RTC no contesta).
- **Modo acelerómetro**: arriba los tres ejes en g; abajo una gráfica que se desplaza (±2 g, línea punteada en 0 g, marcas en ±1 g). La tira es un nivel de burbuja con el eje X: verde a nivel, naranja inclinado.

## Cómo está hecha la tira por SPI

SPI1 a 4 MHz → 0.25 µs por bit. Cada bit del WS2812B (1.25 µs) se manda como 5 bits de SPI: `0 → 11000` (alto 0.5 µs) y `1 → 11100` (alto 0.75 µs). 24 bits por LED × 5 = 15 bytes por LED. Se envía por DMA (DMA2 stream 3, canal 3) para que no haya huecos entre bytes. SCK no se saca al pin porque PA5 es LD2.

## Compilar

Igual que la tarea 3 (extensión STM32 de VS Code, preset Debug). Los `.c` de la HAL se toman de `CMSIS_ROOT` (`~/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.0`), así que esta carpeta no tiene `Drivers/`. En `stm32f4xx_hal_conf.h` se activaron además `HAL_ADC_MODULE_ENABLED`, `HAL_I2C_MODULE_ENABLED` y `HAL_SPI_MODULE_ENABLED`.
