# proyecto_emg — Proyecto final Taller V 2026-S2

**Valentina Lopera Urrego**

Electromiógrafo de superficie (sEMG) con la Nucleo-F411RE a 100 MHz y librerías HAL, organizado como una máquina de estados (FSM) en `main.c`. Las interrupciones solo levantan banderas; el `while(1)` las revisa y hace el trabajo.

**Etapa 2 (esta versión):** la señal del EMG entra por **PA0**. El ADC1 la muestrea a 3840 Hz (disparado por el TIM2) con DMA circular; cada 66,7 ms se calcula una FFT de 512 puntos y de ahí salen la fuerza (% de la contracción máxima) y la frecuencia mediana. La simulación de la etapa 1 sigue disponible (`sim wave`, `sim bot`, `force N`).

## Conexiones

| Módulo | Pin del módulo | Nucleo | Notas |
|---|---|---|---|
| OLED SSD1306 (0x3C) | VCC / GND / SCL / SDA | 3V3 / GND / PB6 / PB7 | I2C1 a 400 kHz, sola en el bus |
| Tira WS2812B (4 LEDs) | DIN | PA7 (D11) | SPI1 MOSI con DMA |
| | +5V / GND | 5V (con un diodo en serie) / GND | el diodo baja VDD para que el "1" de 3.3 V alcance |
| LED de estado | — | PH1 | blink de 250 ms con TIM4 |
| Terminal | — | PA2 / PA3 | USART2 por el USB del ST-Link |
| EMG | nodo del adaptador de nivel | PA0 (A0) | ADC1_IN0, TIM2 a 3840 Hz, DMA2 stream 0 |
| | tierra del circuito analógico | GND | **un solo cable** al bus de tierra |
| Joystick | VCC / GND | **3V3** (no 5 V) / GND | el ADC solo mide hasta 3,3 V |
| | VRX / VRY | PA1 (A1) / PA4 (A2) | ADC1 canales 1 y 4 (scan con el EMG) |
| | SW | PB0 (A3) | EXTI0, con filtro RC (abajo) |
| Botón azul B1 | — | PC13 | EXTI13, hace lo mismo que el SW |
| *Reservado:* servo | señal | PA6 | TIM3_CH1, 50 Hz (si alcanza) |

## Relojes y timers

- HSI 16 MHz → PLL: /8 × 100 /2 = **100 MHz** (SYSCLK y AHB).
- APB1 /2 = 50 MHz (USART2, I2C1; TIM3 y TIM4 reciben 100 MHz).
- APB2 /1 = 100 MHz (SPI1 /16 = 6.25 MHz).
- **TIM2: 3839,95 Hz** (100 MHz / 26042), sin interrupción: su TRGO dispara el ADC1.
- **TIM3: 20 ms** (tick de la aplicación). **TIM4: 250 ms** (blink).
- Un cuadro de la OLED cada 3 ticks (60 ms, ~16 cuadros/s), una página por pasada de la FSM.

## Etapa analógica → ADC

Salida de U2C (pin 8 del TL074, antes del rectificador de los LEDs) → R1 47 kΩ + trimmer 100 kΩ → **nodo** → PA0.
En el nodo: 22 kΩ a 3,3 V, 39 kΩ ∥ 47 kΩ a GND, 33 nF a GND, 1N5819 a 3,3 V y 1N5819 desde GND.
Medido con la contracción máxima: centro ≈ 1,72 V, 1,72 Vpp (Max 2,64 V).

La FFT del osciloscopio mostró la energía del EMG entre ~20 y ~450 Hz (más alta entre 20 y 250 Hz) y rayas de interferencia en los armónicos de la red (≈120, 240, 360… Hz).

## Procesamiento del EMG

- **fs = 3840 Hz, N = 512** → 7,5 Hz por bin. 60 Hz cae exacto en el bin 8 y sus armónicos en 16, 24, 32…
- Ventana de 133 ms; una FFT nueva cada 66,7 ms (se reusa la mitad de la anterior).
- Por ventana: se resta el DC → **ventana de Hann** → FFT radix-2 (float) → potencia de los bins de 22,5 a 450 Hz **sin los múltiplos de 60 Hz ni sus vecinos** → RMS de la banda (mV) por Parseval.
- **Fuerza (%)** = (RMS − RMS reposo) / (RMS máximo − RMS reposo) × 100, con `cal rest` y `cal max`.
- **Frecuencia mediana**: la frecuencia que parte la potencia de la banda en dos mitades (baja con la fatiga).
- **SAT** en la pantalla si alguna muestra toca 0 o 3,3 V.

Verificado en el computador con señales conocidas: FFT contra DFT directa (error 5×10⁻⁵); seno de 100 Hz → RMS correcto (227,3 contra 227,9 mV); los armónicos de 120 y 240 Hz no cambian el RMS con el notch; una onda de 3 Hz de 285 mV deja solo 6 mV en la banda; la frecuencia mediana del ruido blanco da 236,6 Hz (centro de la banda).

## Joystick y menú

- El ADC1 trabaja en **modo scan de 3 canales**: cada disparo del TIM2 convierte EMG (PA0) → VRX (PA1) → VRY (PA4). Los tres a 3840 Hz; el DMA los guarda intercalados en `adc_buf[1536]`.
- Cada 66,7 ms se promedian las 256 lecturas de cada eje. Por debajo de 1000 cuentas o por encima de 3000 cuenta como movido; en medio es zona muerta. Un movimiento = un paso; sostenido repite cada 0,2 s después de 0,4 s.
- **SW (o B1)**: en el menú oprime el botón seleccionado; en cualquier otro modo abre el menú. En el modo señal, arriba/abajo cambian el zoom.
- Menú: FUERZA, JUEGO (sesión nueva), SEÑAL, FFT, CAL 0 % (cal rest) y CAL 100 % (cal max).

**Filtro del botón SW** (el mismo de Sara), más una confirmación por software a los 30 ms:

```
3V3 --[10 kΩ]--+-- SW del joystick (al oprimir une este punto con GND)
               |
            [1 kΩ]
               |
               +-- PB0
               |
            [100 nF]
               |
GND -----------+
```

Al soltar, el condensador se carga por 10 k + 1 k (τ ≈ 1,1 ms) y los rebotes no alcanzan al pin. El EXTI solo anota la hora del flanco; 30 ms después la FSM lee el pin y, si sigue en 0, es una pulsación de verdad.

Si el joystick quedó girado en la protoboard: `joy swap`, `joy invx`, `joy invy`.

## Para que la pantalla no se vuelva a pausar

En el examen el resultado de cada envío a la OLED se ignoraba y la pantalla compartía el I2C1 con el MPU6050: si un mensaje fallaba, los siguientes también, y la pantalla se congelaba. Ahora:

1. Cada página revisa si salió (`oled_FlushStep` devuelve `OLED_STEP_ERROR`).
2. Con un error se deja de dibujar y se recupera: `HAL_I2C_DeInit`, 9 pulsos de SCL, `HAL_I2C_Init` y la secuencia de arranque de la OLED. Si no contesta, reintenta cada 1 s (se puede desconectar y volver a conectar).
3. Watchdog: si un cuadro lleva más de 1 s sin terminar, se recupera.
4. Cada 5 s se reenvía la configuración (`oled_KeepAlive`), sin apagar la pantalla.
5. La OLED va sola en el I2C1.

El comando `oled` muestra cuadros enviados, errores, recuperaciones y watchdogs.

## Comandos (CoolTerm 115200 8N1, *Local Echo* apagado)

| Grupo | Comando | Qué hace |
|---|---|---|
| General | `help` | Lista de comandos |
| | `info` | Relojes, pantalla, tira, modo y fuerza |
| | `mode menu\|force\|game\|signal\|fft` | Qué muestra la pantalla |
| Joystick | `joy` | VRX, VRY (cuentas y mV), dirección, pulsaciones |
| | `joy swap\|invx\|invy` | Cambia los ejes o los invierte |
| | `zoom 1\|2\|4` | Zoom vertical del modo `signal` (2 y 4 amplían alrededor del nivel DC) |
| EMG | `emg` | RMS de la banda, fuerza, frecuencia mediana, DC, mín/máx, saturación |
| | `cal` / `cal rest` / `cal max` | Ver calibración / 3 s relajada (0 %) / 3 s apretando al máximo (100 %) |
| | `band LO HI` | Banda en Hz para la fuerza (por defecto 20 450) |
| | `notch on\|off` | Saltar 60 Hz, sus armónicos y sus vecinos |
| | `emg capture` | Guarda la siguiente ventana (512 muestras) |
| | `emg dump` | Manda la captura: `muestra,cuentas,mV` |
| | `fft dump` | Manda el espectro de la captura: `Hz,uV RMS` |
| Simulación | `sim off` | Vuelve a la señal del EMG |
| | `sim wave` | Sube y baja sola (6 s) |
| | `sim bot` | En el juego sigue la zona como un paciente |
| | `force 0..100` | Valor fijo en % |
| | `peak reset` | Borra el máximo (la rayita sobre la barra) |
| | `reps reset` | Repeticiones en 0 |
| Juego | `game start` | Sesión nueva (10 contracciones) |
| | `game level 1..5` | Nivel con el que empieza la sesión |
| Tira LED | `led on\|off` | Enciende o apaga la tira |
| | `bright 0..100` | Brillo en % |
| Pantalla | `oled` | Cuadros, errores I2C, recuperaciones |
| | `oled reset` | Fuerza una recuperación |

## Pantallas

- La OLED es **bicolor** (filas 0–15 amarillas, 16–63 azules): el texto pequeño va arriba y lo grande abajo, sin cruzar la línea.
- La esquina superior derecha dice **EMG** (señal real), **SAT** (la señal tocó 0 o 3,3 V: girar el trimmer) o **SIM** (simulación). Durante la calibración el título muestra `CAL REPOSO 3…` o `CAL APRIETA 3…`.
- `mode force`: fuerza en % (grande), barra de 20 cuadritos (5 % cada uno), flechita debajo que sigue la fuerza, rayita encima en el máximo de la sesión, repeticiones.
- `mode signal`: la señal de PA0 como un osciloscopio pequeño (0,53 s en pantalla). Cada columna es una raya del mínimo al máximo de 16 muestras. Con `zoom 1` va de 0 a 3,3 V; con `zoom 2` o `zoom 4` se amplía alrededor del nivel DC. Arriba: RMS de la banda y nivel DC.
- `mode fft`: el espectro de 0 a 480 Hz (64 barras de 7,5 Hz) en escala de 40 dB. Las punteadas verticales marcan la banda de la fuerza (22,5–450 Hz). Arriba: frecuencia mediana y RMS.
- `mode game`: "mantente en la zona". La zona avanza de derecha a izquierda y la bolita es la fuerza. Se alterna **contraer** y **relajar**. Estrella si en una contracción está ≥ 60 % del tiempo dentro de la zona; 3 seguidas suben de nivel (zona más angosta). 10 contracciones y resumen.
- Tira: en fuerza es una barra (verde, azul, amarillo, rojo); en el juego, verde = dentro, azul = falta fuerza, rojo = se pasó.

## Archivos

| Archivo | Contenido |
|---|---|
| `Core/Src/main.c` | FSM, ADC (EMG + joystick) + FFT + fuerza, menú, simulación, juego, pantallas, comandos, inicialización y callbacks |
| `Core/Src/stm32f4xx_it.c` | Vectores de interrupción |
| `Core/Src/oled.c` + `font5x7.c` | Driver de la OLED (framebuffer de 1024 bytes, manejo de errores) y la fuente |
| `Core/Src/ws2812.c` | Driver de la tira (cada bit del LED = un byte de SPI) |
| `Drivers/STM32F4xx_HAL_Driver/Src` | Fuentes de la HAL que usa el proyecto |
