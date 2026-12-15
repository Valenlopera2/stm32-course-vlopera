# proyecto_emg — Proyecto final Taller V 2026-S2

**Valentina Lopera Urrego**

Electromiógrafo de superficie (sEMG) con la Nucleo-F411RE a 100 MHz y librerías HAL, organizado como una máquina de estados (FSM) en `main.c`. Las interrupciones solo levantan banderas; el `while(1)` las revisa y hace el trabajo.

**Etapa 2 (esta versión):** la señal del EMG entra por **PA0**. El ADC1 la muestrea a 3840 Hz (disparado por el TIM2) con DMA circular; cada 66,7 ms se calcula una FFT de 512 puntos y de ahí salen la fuerza (% de la contracción máxima) y la frecuencia mediana. Para probar sin electrodos queda solo el DEMO (`demo on` / `demo off`).

## Conexiones

| Módulo | Pin del módulo | Nucleo | Notas |
|---|---|---|---|
| OLED SSD1306 (0x3C) | VCC / GND / SCL / SDA | 3V3 / GND / PB6 / PB7 | I2C1 a 100 kHz, sola en el bus |
| Interruptor de la OLED (opcional) | PNP 2N3906 / BC557 / S8550 | emisor a 3V3, colector a VCC de la OLED, base a **PC0** por 1 kΩ | PC0 = 0 prende la pantalla. Si se traba, el programa la apaga 0,5 s y la vuelve a prender solo. Sin el transistor todo funciona igual |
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
- Un cuadro de la OLED se pide cada 3 ticks (60 ms); mandarlo tarda ~100 ms a 100 kHz, así que quedan ~10 cuadros/s. Una página (~12 ms) por pasada de la FSM.
- **Por qué el I2C va a 100 kHz y no a 400 kHz:** con las pull-up de 10 kΩ del módulo y los cables de la protoboard (~100–150 pF), cada flanco de subida tarda ~1 µs (t ≈ 0,85·R·C). El modo rápido (400 kHz) pide máximo 0,3 µs: los bits quedaban al límite, había errores de I2C seguido y a veces la pantalla se trababa sosteniendo SDA en 0 (solo volvía quitándole el VCC). El modo estándar (100 kHz) acepta flancos de hasta 1 µs. Si se quiere volver a 400 kHz, poner pull-up externas de 2,2–4,7 kΩ a 3,3 V en SDA y SCL.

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
- **El programa arranca siempre en el menú.**
- **SW (o B1)**: en el menú oprime el botón seleccionado; en cualquier otro modo vuelve al menú. En el modo señal, arriba/abajo cambian el zoom.
- Menú (2 × 4): FUERZA, JUEGO, SEÑAL, FFT, CAL 0 % (cal rest), CAL 100 % (RECORD o PERSONAL), RANKING y LEDS.
- **DEMO** (simulación sin electrodos) ya no está en el menú: se prende y apaga por la terminal con `demo on` / `demo off`. Arriba a la derecha la pantalla dice `SIM` mientras está prendido.
- **LEDS** (`mode led`): para ver si la tira funciona, como en el examen. Los 4 LEDs como cuadros (lleno = prendido, vacío = apagado), la letra de su color (V verde, A azul, N naranja, R rojo), el % de fuerza desde el que se prende cada uno (10, 35, 60, 85 %), la fuerza de ahora y el brillo. Arriba/abajo cambian el brillo de a 10 %; los lados prenden o apagan la tira. Lo que se ve es lo que se le mandó a la tira: si un LED sale lleno en la pantalla y no prende de verdad, el problema es de cableado, diodo o 5 V, no del programa.
- **FUERZA** y **JUEGO** piden primero el nivel (arriba/abajo, botón para arrancar):
  - Juego: nivel 1 a 5 (zona de 30 % a 14 %).
  - Prueba de fuerza: nivel 1 = 3 repeticiones, 2 = 5, 3 = 10. En esa misma pantalla, **izquierda/derecha** escoge con qué se compara la fuerza: `< vs PERSONAL >` o `< vs RECORD >` (si ya hay récord). La pantalla de fuerza lo muestra a la derecha (`vs PERSONAL` / `vs RECORD`) en vez de las repeticiones; durante la prueba las repeticiones van en el título (`PRUEBA N1 2/3`).

## Calibración (CAL 0 % y CAL 100 %)

El micro mide la señal en **mV RMS** (qué tan grande es en la banda de 20–450 Hz). Para pasarla a % necesita dos referencias: el RMS en reposo (0 %) y el RMS apretando al máximo (100 %). Después: `fuerza % = (RMS − reposo) / (máximo − reposo) × 100`.

Cada calibración tiene su pantalla en 4 pasos:

1. **PREPARADO** (1 s) y **LISTO** (1 s): todavía no mide.
2. **RELAJA** o **APRIETA!** contando **1, 2, 3**: son los 3 s en que mide. En reposo promedia; en máximo guarda el valor más alto.
3. **LISTO!** con el valor guardado (o **REPITE** si en CAL 100 % la señal no subió al menos 1,5 veces el reposo). A los 2,5 s vuelve al menú.

Oprimir el botón durante la cuenta la cancela sin cambiar nada. La calibración se guarda en la flash.

### Dos clases de 100 %

**CAL 100 %** primero pregunta cuál 100 % usar (el joystick cambia de botón y el botón arranca; debajo de cada uno se ve su valor en mV):

| | Qué es el 100 % | Al medir |
|---|---|---|
| **RECORD** | El máximo que se ha medido hasta ahora (de quien sea) | Si lo supera: **NUEVO!** y ese es el récord nuevo. Si no: muestra a qué **%** del récord llegó (`hoy 82 de 280 mV`) y el récord no cambia |
| **PERSONAL** | La fuerza de hoy de quien esté conectado | Lo que apriete pasa a ser su 100 %. Si de paso supera el récord, el récord también sube |

Se guardan los dos valores. **La fuerza (pantalla y LEDs) siempre arranca contra el PERSONAL**: al prender la placa y cada vez que se vuelve al menú. El RECORD solo se usa dentro de la prueba de fuerza si se escoge ahí (`< vs RECORD >`); medir el récord no cambia esto, solo sube el récord si se supera. La pantalla de fuerza dice `vs RECORD` o `vs PERSONAL`. Al pasar de la versión anterior de la flash, el máximo que estaba guardado queda como personal y como récord.

## Prueba de fuerza y ranking

1. La persona contrae y relaja las repeticiones del nivel (la pantalla dice `PRUEBA N1 2/3`).
2. Al terminar la última y relajar: **TU MÁXIMO** en % y en mV RMS.
3. Botón → escribir el nombre, **hasta 5 letras estilo arcade**: arriba/abajo cambian la letra (vacío, A–Z, 0–9), izquierda/derecha cambian de lugar, el botón confirma. El nombre arranca en `_____`: cada `_` es un lugar **sin letra**, así que se pueden poner nombres de 1 a 5 letras (los vacíos de los lados se recortan).
   - Después de la quinta letra hay un **cuadrito con X**: oprimir ahí **cancela** y la prueba no se guarda, como si no se hubiera hecho (vuelve al menú).
   - Con el nombre vacío (`_____`) el botón **no guarda**: abajo dice `pon 1 letra o ve a X`. Así un doble clic ya no deja `???` en el ranking.
   - Los nombres del ranking **solo se editan por la terminal** (CoolTerm), no en la pantalla: `rank name` y `rank del`.
   - Si el nombre **ya está en el ranking**, no se repite: si esta vez hizo más fuerza se actualiza su marca (**"nuevo record!"**); si no, queda la anterior (**"tu record sigue"**).
4. Se muestra el **ranking** de la prueba con el nuevo resaltado (o "no entraste al top 5"). Izquierda/derecha cambia al otro ranking.

### Dos rankings

| | Ordena por | Quién entra |
|---|---|---|
| **MÁXIMO** | mV RMS: quién tiene más fuerza (medida absoluta) | Toda prueba |
| **PERSONAL** | % de su propio 100 %: qué tanto se supera cada quien | Solo las pruebas `vs PERSONAL` |

- El % de la prueba se calcula sin el tope de 100: si alguien supera su 100 % sale, por ejemplo, **116 %**.
- Para que el ranking personal sea justo, **cada persona hace su CAL 100 % PERSONAL antes de su prueba**. Si no, su % queda contra el 100 % de la persona anterior.
- La regla del mismo nombre aplica en cada ranking por separado.

El ranking MÁXIMO usa **mV RMS** porque el % depende de la calibración; los mV son la medida absoluta de la señal con el mismo montaje.

**Ranking y calibración se guardan en la flash** (sector 7, `0x08060000`), así que no se pierden al resetear. El linker (`stm32f411xe_flash.ld`) se recortó a 384 KB para que el programa nunca llegue a ese sector. Guardar borra el sector (~1 s) y escribe 152 bytes con registros (`FLASH->KEYR`, `CR`, `SR`). Una suma de verificación descarta datos dañados.

**Filtro del botón SW** (el mismo de Sara), más una confirmación por software a los 40 ms:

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

Al soltar, el condensador se carga por 10 k + 1 k (τ ≈ 1,1 ms) y los rebotes no alcanzan al pin. El EXTI solo anota la hora del flanco; 40 ms después la FSM lee el pin y, si sigue en 0, es una pulsación de verdad.

**Una pulsación = un clic:** después de aceptar una pulsación, el botón queda bloqueado hasta que se **suelte** (60 ms seguidos sin oprimir), y entre dos pulsaciones aceptadas hay mínimo 250 ms. Así los rebotes largos del joystick, o dejarlo oprimido, ya no cuentan doble.

Si el joystick quedó girado en la protoboard: `joy swap`, `joy invx`, `joy invy`.

## Para que la pantalla no se vuelva a pausar

En el examen el resultado de cada envío a la OLED se ignoraba y la pantalla compartía el I2C1 con el MPU6050: si un mensaje fallaba, los siguientes también, y la pantalla se congelaba. Ahora:

1. Cada página revisa si salió (`oled_FlushStep` devuelve `OLED_STEP_ERROR`).
2. Con un error se deja de dibujar y se recupera: `HAL_I2C_DeInit`, 9 pulsos de SCL, `HAL_I2C_Init` y la secuencia de arranque de la OLED. Si no contesta, reintenta cada 0,5 s.
3. Watchdog: si un cuadro lleva más de 1 s sin terminar, se recupera.
4. Cada 0,5 s se reenvía **toda** la configuración (`oled_KeepAlive`), sin apagar la pantalla.

**Si la pantalla se traba (SDA en 0):** a veces un pico de ruido deja el chip de la pantalla sosteniendo SDA en 0, y no se suelta con pulsos de SCL, solo quitándole la corriente. Con el PNP en PC0 el programa lo hace solo: después de 2 intentos seguidos con SDA en 0 la apaga 0,5 s (poniendo SDA y SCL en 0 para que no se alimente por ellas), la prende, espera 150 ms y la arranca de nuevo. `oled reset` hace lo mismo a mano. Sin el transistor hay que quitarle el VCC 2 s. Los pines del I2C van en velocidad LOW (flancos suaves: menos rebote en los cables).

**Desconectar y volver a conectar la pantalla sin reiniciar la placa:**
- Al desconectarla, el I2C falla: se borra lo dibujado, la terminal dice `[oled] desconectada: reintento cada 0.5 s` y lo demás (EMG, tira, joystick) sigue funcionando.
- Al conectarla, contesta: se arranca desde cero (secuencia completa, en negro) y se redibuja. La terminal dice `[oled] conectada de nuevo: arranco desde cero`.
- Si se desconecta y se conecta tan rápido que el I2C no alcanza a fallar, la pantalla se reinicia apagada y con su configuración de fábrica; el reenvío de cada 0,5 s la deja bien en menos de medio segundo.
- Recomendación de montaje: conectar primero GND y de último quitarlo; con la placa prendida, la pantalla mejor se desconecta y conecta de una sola vez (los 4 cables juntos).
5. La OLED va sola en el I2C1.

El comando `oled` muestra cuadros enviados, errores, recuperaciones y watchdogs.

## Comandos (CoolTerm 115200 8N1, *Local Echo* apagado)

| Grupo | Comando | Qué hace |
|---|---|---|
| General | `help` | Lista de comandos |
| | `info` | Relojes, pantalla, tira, modo y fuerza |
| | `mode menu\|force\|game\|signal\|fft\|led` | Qué muestra la pantalla |
| Prueba y ranking | `test 1..3` | Prueba de fuerza de 3, 5 o 10 repeticiones |
| | `rank` / `rank clear [max\|personal]` | Ver los dos rankings / borrar los dos o solo uno (también de la flash; la calibración no se toca) |
| | `rank name max\|personal N NOMBRE` | Cambia el nombre del puesto N (1 a 5 letras o números; las minúsculas pasan a mayúsculas). Ej.: `rank name max 2 JUAN` |
| | `rank del max\|personal N` | Borra el puesto N; los de abajo suben. Ej.: `rank del max 3` |
| Joystick | `joy` | VRX, VRY (cuentas y mV), dirección, pulsaciones |
| | `joy arriba\|abajo\|izq\|der` | Mueve la selección igual que la palanca (llama a la misma función `ui_Move`) |
| | `joy clic` | Igual que oprimir el botón del joystick (`ui_Press`): sirve para manejar todo el equipo desde la terminal |
| | `joy swap\|invx\|invy` | Cambia los ejes o los invierte |
| | `zoom 1\|2\|4` | Zoom vertical del modo `signal` (2 y 4 amplían alrededor del nivel DC) |
| EMG | `emg` | RMS de la banda, fuerza, frecuencia mediana, DC, mín/máx, saturación |
| | `cal` / `cal rest` | Ver calibración (reposo, personal, récord y cuál se usa) / 3 s relajada (0 %) |
| | `cal max` / `cal record` | 3 s apretando: 100 % PERSONAL / 100 % RECORD (solo sube si se supera) |
| | `cal usar record\|personal` / `cal record reset` | Cambia el 100 % sin medir, hasta volver al menú / borra el récord |
| | `cal set REPOSO MAXIMO [RECORD]` | Escribe la calibración a mano en mV RMS y la guarda (por si se borra la flash). Ej.: `cal set 15 545` |
| | `band LO HI` | Banda en Hz para la fuerza (por defecto 20 450) |
| | `notch on\|off` | Saltar 60 Hz, sus armónicos y sus vecinos |
| | `emg capture` | Guarda la siguiente ventana (512 muestras) |
| | `emg dump` | Manda la captura: `muestra,cuentas,mV` |
| | `fft dump` | Manda el espectro de la captura: `Hz,uV RMS` |
| | `fft picos` | Los picos marcados en la pantalla (Hz y dB) |
| Simulación | `demo on\|off` | DEMO: simulación sin electrodos (la pantalla dice SIM) / vuelve a la señal real |
| | `peak reset` | Borra el máximo (la rayita sobre la barra) |
| | `reps reset` | Repeticiones en 0 |
| Juego | `game start` | Sesión nueva (5 contracciones) |
| | `game level 1..5` | Nivel con el que empieza la sesión |
| Tira LED | `led on\|off` | Enciende o apaga la tira |
| | `bright 0..100` | Brillo en % |
| Pantalla | `oled` | Cuadros, errores I2C, recuperaciones |
| | `oled reset` | Apaga la pantalla 0,5 s (PNP en PC0) y la vuelve a arrancar |

## Pantallas

- La OLED es **bicolor** (filas 0–15 amarillas, 16–63 azules): el texto pequeño va arriba y lo grande abajo, sin cruzar la línea.
- La esquina superior derecha dice **EMG** (señal real), **SAT** (la señal tocó 0 o 3,3 V: girar el trimmer) o **SIM** (simulación). Durante la calibración el título muestra `CAL REPOSO 3…` o `CAL APRIETA 3…`.
- `mode force`: fuerza en % (grande), barra de 20 cuadritos (5 % cada uno), flechita debajo que sigue la fuerza, rayita encima en el máximo de la sesión, repeticiones.
- `mode signal`: la señal de PA0 como un osciloscopio pequeño (0,53 s en pantalla). Cada columna es una raya del mínimo al máximo de 16 muestras. Con `zoom 1` va de 0 a 3,3 V; con `zoom 2` o `zoom 4` se amplía alrededor del nivel DC. Arriba: el **estado de la señal**, el RMS de la banda y el nivel DC. El estado solo se muestra (no cambia la fuerza, la calibración ni el juego) y cambia cuando se repite ~0,4 s: **CON SENAL**; **SIN SENAL** si la ventana varía menos de 30 cuentas (~24 mV), el DC no está entre 0,4 y 2,9 V o el RMS de la banda es menor que 6 mV (medido: sin electrodos ~2 mV, relajada ~15 mV; se ajusta con `emg umbral N`); **SATURADA** si toca 0 o 3,3 V; SIN SENAL y SATURADA salen en un recuadro lleno y la gráfica se sigue viendo. El comando `emg` también muestra el estado, la red en mV y cuántas veces supera el fondo.
- `mode fft`: el espectro de 0 a 480 Hz (64 barras de 7,5 Hz) en escala de 40 dB. Las punteadas verticales marcan la banda de la fuerza (22,5–450 Hz). Arriba: frecuencia mediana y RMS. Encima de las barras salen los **picos principales** (hasta 3, separados al menos 75 Hz) con su frecuencia en Hz; si el pico está en 60 Hz o un múltiplo, el número va en un **recuadro**: es interferencia de la red eléctrica, no músculo.
- `mode game`: "mantente en la zona". La zona avanza de derecha a izquierda y la bolita es la fuerza. Se alterna **contraer** y **relajar**. Estrella si en una contracción está ≥ 60 % del tiempo dentro de la zona; 3 seguidas suben de nivel (zona más angosta). 5 contracciones y resumen. No hay que ser exacto: cuenta como dentro desde el 75 % del piso de la zona hasta el 125 % del techo (`GAME_TOL_PCT` en main.c). Ej.: zona 30–50 % → vale de 22,5 % a 62,5 %.
- Tira: en fuerza es una barra (verde, azul, amarillo, rojo); en el juego, verde = dentro, azul = falta fuerza, rojo = se pasó.

## Archivos

| Archivo | Contenido |
|---|---|
| `Core/Src/main.c` | FSM, ADC (EMG + joystick) + FFT + fuerza, menú, simulación, juego, pantallas, comandos, inicialización y callbacks |
| `Core/Src/stm32f4xx_it.c` | Vectores de interrupción |
| `Core/Src/oled.c` + `font5x7.c` | Driver de la OLED (framebuffer de 1024 bytes, manejo de errores) y la fuente |
| `Core/Src/ws2812.c` | Driver de la tira (cada bit del LED = un byte de SPI) |
| `Drivers/STM32F4xx_HAL_Driver/Src` | Fuentes de la HAL que usa el proyecto |
