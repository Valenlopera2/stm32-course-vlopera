# examen_1 — OLED + MPU6050 + tira WS2812B + ADC (HAL, FSM)

Mismo esquema del Taller Joystick ADC UART: FSM en `main.c` (estados, eventos y banderas que levantan los callbacks), funciones `init_...()` con HAL, y los vectores en `stm32f4xx_it.c`. Los drivers de la pantalla, el MPU6050, la tira y el Tiny RTC están en `oled.c`, `mpu6050.c`, `ws2812.c` y `ds1307.c`.

## Conexiones

| Módulo | Pin del módulo | Nucleo |
|---|---|---|
| OLED 0.96" | VCC / GND / SCL / SDA | 3V3 / GND / PB8 (D15) / PB9 (D14) |
| MPU6050 (GY-521) | VCC / GND / SCL / SDA / **AD0** | 3V3 o 5V / GND / PB8 / PB9 / **3V3** |
| Tira (5 LEDs) | +5V / -5V(GND) / **DI** / DO / GND | 5V / GND / **PA7 (D11)** / libre / GND |
| Potenciómetro | extremos / cursor | 3V3 y GND / PA0 (A0) |
| (opcional) 2º pot o eje Y del joystick | cursor | PA1 (A1) |
| Tiny RTC (cuando tenga pila) | VCC / GND / SCL / SDA | **5V** / GND / PB8 / PB9 |

En la tira, conecta el extremo que dice **DI** (la flecha impresa apunta en el sentido en que viajan los datos). DO es la salida para encadenar otra tira, así que queda libre.

## Comandos (CoolTerm 115200 8N1, activa *Local Echo*)

`help`, `info`, `scan`, `mode clock|accel`, `time HH:MM:SS`, `axis x|y|z|all`, `stream on|off`,
`led auto|off|rainbow|red|green|blue|white`, `led R G B` (0..255), `bright auto|0..100`.

- `led auto`: en modo hora cada LED son 12 s del minuto; en modo acelerómetro es un nivel de burbuja (verde a nivel, naranja inclinado).
- `bright auto`: el brillo lo pone el potenciómetro de PA0.
- Sin Tiny RTC, `time` pone en hora un reloj por software (HAL_GetTick). Si el RTC contesta, se usa el RTC.

## Graficar en el PC

```bash
pip install pyserial matplotlib
python3 tools/plot_serial.py            # cierra CoolTerm antes
```

Grafica PA0, PA1 (en V) y X, Y, Z (en g). Tiene botones para cambiar de modo.
