# ADC en la NUCLEO-F411RE — Preguntas de repaso y "Break it"

Respuestas a las preguntas de la guía, proyecto por proyecto. Los "Break it" indican
qué línea cambiar y qué se debe observar. Lo observado es lo que predice la guía y el
código de los proyectos; falta confirmarlo en la placa.

Reloj usado en todo: HSI 16 MHz, sin PLL. ADC1 canal 8 = PB0. VREF+ = 3.3 V.

---

# Proyecto 1 — `hal_simple_adc` (polling)

## Break it

**Experimento 1: sin reloj del ADC.**
En `adc1_Init()`, comenta `__HAL_RCC_ADC1_CLK_ENABLE();`. Compila y carga.
- Se ve: cada 500 ms sale `error: ADC timeout`. El LED sigue parpadeando.
- Por qué: con el reloj apagado el ADC ignora todas las escrituras a sus registros, pero
  `HAL_ADC_Init()` y `HAL_ADC_ConfigChannel()` igual devuelven `HAL_OK`, porque escriben
  registros y no los leen de vuelta. El problema solo aparece cuando se espera una
  conversión que nunca llega.

**Experimento 2: además, espera infinita.**
Con el reloj aún comentado, en `adc1_ReadAndPrint()` cambia `ADC_TIMEOUT_MS` por
`HAL_MAX_DELAY` en `HAL_ADC_PollForConversion()`.
- Se ve: tras `Hello from STM32` el terminal se queda en silencio. El LED sigue parpadeando.
- Por qué: la interrupción de TIM11 sigue corriendo (CPU viva), pero el `while(1)` quedó
  atrapado dentro de `PollForConversion`, esperando un EOC que no llega.

Restaura el reloj y el timeout al terminar.

## Preguntas de repaso

1. **¿Por qué el reloj va antes de `HAL_ADC_Init()`? ¿Qué hook vacío se llama adentro?**
   `HAL_ADC_Init()` llama a `HAL_ADC_MspInit()` (débil y vacío) justo antes de escribir
   los registros. Ese hook sería el lugar para relojes y pines, pero aquí está vacío, así
   que `adc1_Init()` debe habilitar los relojes y configurar el pin antes. Un periférico
   ignora las escrituras mientras su reloj está apagado.

2. **¿Cuál es el reloj del ADC y cuánto dura una conversión?**
   APB2 = 16 MHz, prescaler /2 → ADCCLK = 8 MHz.
   Tconv = (15 + 12) ciclos / 8 MHz = 3.375 µs.

3. **¿Qué valor para 1.0 V y para 2.5 V?**
   code = Vin × 4095 / 3.3.
   1.0 V → 1240.9 ≈ **1241**. 2.5 V → 3102.3 ≈ **3102**.

4. **¿Por qué hay que llamar a `HAL_ADC_Start()` antes de cada lectura? ¿Qué lo cambiaría?**
   Con `ContinuousConvMode = DISABLE` y arranque por software, el ADC hace una sola
   conversión y se detiene. Lo cambiaría poner `ContinuousConvMode = ENABLE` (convierte sin
   parar) o un disparo externo por hardware, como el timer del Proyecto 3.

5. **¿Por qué `HAL_ADC_Init()` devolvió `HAL_OK` con el reloj apagado? ¿Qué lo detectó?**
   Porque solo escribe registros y no verifica que la escritura haya surtido efecto. Lo
   detectó `HAL_ADC_PollForConversion()`, al vencer su timeout sin ver el flag EOC.

6. **¿Por qué el terminal calla pero el LED sigue en el segundo experimento?**
   El LED lo mueve la interrupción de TIM11, que sigue ejecutándose. El terminal calla
   porque el bucle principal está bloqueado en `PollForConversion`, esperando para siempre.
   Es la "regla del latido": LED vivo y terminal mudo = CPU bien, bucle principal atascado.

7. **¿Por qué nunca 5 V en el potenciómetro?**
   El pin analógico solo admite entre 0 y 3.3 V (más una pequeña tolerancia). 5 V excede
   el máximo y puede dañar la entrada del ADC o el microcontrolador.

8. **Si el bucle también hiciera un trabajo de 20 ms, ¿qué tan exactas serían las lecturas?
   ¿Qué haría falta para leer cada 1 ms?**
   Los instantes de lectura se desplazarían hasta unos 20 ms: el programa solo mide cuando
   el bucle llega a la comprobación, así que hay jitter. Para muestrear a intervalos
   exactos de 1 ms hay que dejar que un timer dispare la conversión por hardware (Proyecto 3).

---

# Proyecto 2 — `hal_adc_interrupt`

## Break it

**Experimento 1: sin NVIC para el ADC.**
En `adc1_Init()`, comenta `HAL_NVIC_EnableIRQ(ADC_IRQn);`. Compila y carga.
- Se ve: `m` sigue respondiendo y el LED parpadea, pero `c` nunca responde.
- Por qué: la conversión sí ocurre y el flag EOC se activa, pero el segundo interruptor
  está apagado. El NVIC ignora la petición, el callback no corre y `adcDone` se queda en 0.

**Experimento 2: sin pedir el siguiente carácter.**
En `HAL_UART_RxCpltCallback()`, comenta la llamada a `HAL_UART_Receive_IT()`.
- Se ve: la primera tecla funciona; todas las siguientes se ignoran. El LED sigue.
- Por qué: una llamada a `HAL_UART_Receive_IT()` recibe exactamente un carácter y apaga la
  interrupción de recepción. Si nadie pide el siguiente, no llega ninguno.

Restaura las líneas al terminar.

## Preguntas de repaso

1. **`HAL_ADC_Start_IT()` retorna antes de que termine la conversión. ¿Dónde y con qué
   función se lee el resultado?**
   En `HAL_ADC_ConvCpltCallback()` (en `main.c`), con `HAL_ADC_GetValue(hadc)`.
   La llama `HAL_ADC_IRQHandler()` al fin de la conversión.

2. **Los dos interruptores para que el ADC interrumpa y la línea que enciende cada uno.**
   (a) El periférico debe poder pedir la interrupción: lo hace `HAL_ADC_Start_IT()`.
   (b) El NVIC debe aceptar las peticiones: lo hace `HAL_NVIC_EnableIRQ(ADC_IRQn)` en `adc1_Init()`.

3. **Los cuatro eslabones de la cadena y el archivo de cada uno.**
   1. Evento de hardware (EOC) y NVIC saltan al vector `ADC_IRQHandler` de la tabla en
      `startup_stm32f411xx.S`.
   2. Tu `ADC_IRQHandler()` en `stm32f4xx_it.c`.
   3. `HAL_ADC_IRQHandler()` en `stm32f4xx_hal_adc.c`, que detecta qué pasó y limpia flags.
   4. `HAL_ADC_ConvCpltCallback()` en `main.c`.

4. **Nombras el handler `ADC1_IRQHandler`. ¿Compila? ¿Qué pasa al enviar `c`?**
   Compila y enlaza sin un solo warning, porque es una función más con otro nombre. Pero la
   tabla de vectores sigue apuntando a `ADC_IRQHandler`, que sigue siendo el débil que salta
   a `Default_Handler` (un bucle infinito). Al enviar `c`, la primera interrupción de fin de
   conversión cae en ese bucle: el programa principal no vuelve a correr y no hay respuesta.
   El LED sigue parpadeando, porque TIM11 tiene prioridad 0 y sí puede interrumpir al bucle
   (prioridad 1); en cambio USART2 tiene la misma prioridad que el ADC y ya no puede entrar.

5. **¿Por qué `hadc1` y `huart2` son globales y `adc1_PrintValue()` es `static`?**
   `stm32f4xx_it.c` necesita ver los handles mediante `extern`; si fueran `static`, serían
   invisibles ahí y el enlazador diría `undefined reference`. `adc1_PrintValue()` solo se usa
   dentro de `main.c`, así que `static` la mantiene privada a ese archivo.

6. **¿Por qué `dataReceive`, `adcRawData` y `adcDone` son `volatile`?**
   Las escribe una interrupción y las lee el bucle principal. El compilador no sabe de
   interrupciones: en un bucle que nunca las escribe podría leer el valor una vez, guardarlo
   en un registro y no volver a mirar la memoria, de modo que el bucle jamás vería el cambio.
   `volatile` fuerza una lectura real de memoria cada vez.

7. **¿Por qué el callback solo guarda el valor y levanta una bandera, sin imprimir?**
   Corre en contexto de interrupción: congela el bucle principal y bloquea otras
   interrupciones de igual o menor prioridad. Imprimir es un envío bloqueante cuyo timeout
   depende de SysTick (prioridad 15, la más baja), que no puede interrumpir mientras el
   callback corre, así que el timeout no vencería. Lo lento se hace en el bucle principal.

8. **Llega una segunda tecla entre `dataReceive == 'c'` y `dataReceive = 0;`.**
   El callback sobrescribe `dataReceive` con la nueva tecla y, enseguida, el bucle la pone en
   0: la segunda tecla se pierde. Para una persona escribiendo es prácticamente imposible
   (la ventana dura microsegundos). Para un programa que envía comandos rápido a 115200 baud
   (un carácter cada ~87 µs) sí es un problema; haría falta una cola (buffer circular).

9. **Para muestrear 10 000 veces por segundo con este diseño, ¿cuántas interrupciones por
   segundo? ¿Qué se querría que hiciera el hardware?**
   10 000 interrupciones del ADC por segundo, una por muestra. Lo ideal es que un timer
   dispare las conversiones por hardware y el DMA guarde los resultados sin la CPU
   (Proyecto 3).

---

# Proyecto 3 — `hal_adc_dma`

## Break it

**Experimento 1: aliasing.**
Con el generador conectado, envía `c` a 1 kHz: `f = 1000 Hz`. Cambia el generador a
**39 kHz**, envía `c` y luego `s`.
- Se ve: la placa dice `f = 1000 Hz` y CoolTerm grafica un seno limpio de 1 kHz.
- Con 35 kHz y 45 kHz mide 5 kHz en ambos.
- Por qué: un seno de 39 kHz muestreado cada 25 µs da exactamente los mismos números que uno
  de 1 kHz. Todo lo que pase de fs/2 = 20 kHz se pliega a su distancia al múltiplo de fs más
  cercano. El osciloscopio, que muestrea mucho más rápido, sí ve los 39 kHz reales.
- Evita entradas cerca de 20 kHz: con unas 2 muestras por periodo el detector de cruces falla.

**Experimento 2: olvidar el enlace.**
En `adc1_Init()`, comenta `__HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);`. Compila y carga.
- Se ve: el programa arranca normal, pero el primer `c` congela el LED.
- Por qué: `HAL_ADC_Start_DMA()` escribe a través de `hadc1.DMA_Handle`, que sigue siendo un
  puntero nulo. Esa escritura es ilegal y la CPU termina en `HardFault_Handler()`. En el
  depurador, pausa el programa para ver dónde se detuvo.

Restaura la línea al terminar.

## Preguntas de repaso

1. **Con PSC = 0 y ARR = 399 son 40 kHz. ¿Qué ARR da 8 kHz? ¿Cuál es la frecuencia máxima
   sin aliasing?**
   fs = 16 MHz / (ARR + 1) = 8 kHz → ARR + 1 = 2000 → **ARR = 1999**.
   Máxima frecuencia sin aliasing: fs/2 = **4 kHz** (en la práctica, algo menos).

2. **¿Por qué un flanco de subida en PC9 marca el instante en que el ADC inicia una conversión?**
   TIM3 está en PWM modo 1: la salida sube cuando el contador vuelve a 0, o sea, en el evento
   de actualización. Ese mismo evento genera el TRGO que dispara al ADC. Ambos ocurren en el
   mismo instante, así que cada flanco de subida es una muestra.

3. **Los cuatro ajustes del stream DMA y por qué cada uno tiene su valor.**
   - Dirección `DMA_PERIPH_TO_MEMORY`: el dato va del registro del ADC a la RAM.
   - `PeriphInc = DISABLE`: siempre se lee el mismo registro de datos.
   - `MemInc = ENABLE`: cada muestra va a la siguiente posición del buffer.
   - Ancho `HALFWORD` en ambos lados: el resultado es de 12 bits y cabe en 16; el buffer es
     de `uint16_t`.

4. **¿Qué hace `__HAL_LINKDMA` y qué pasó en el Break it sin ella?**
   Guarda la dirección de `hdma_adc1` dentro de `hadc1.DMA_Handle` (y la inversa), para que
   `HAL_ADC_Start_DMA()` encuentre el stream. Sin ella el puntero era nulo y el primer `c`
   provocó un HardFault: el LED se congeló.

5. **En el Proyecto 2 `HAL_ADC_ConvCpltCallback()` significaba "terminó una conversión".
   ¿Qué significa en el 3 y qué handler la llama?**
   Significa "el buffer se llenó" (1024 muestras). La llama la cadena
   `DMA2_Stream0_IRQHandler()` → `HAL_DMA_IRQHandler()` → función interna del ADC en HAL →
   `HAL_ADC_ConvCpltCallback()`.

6. **¿Cuántas interrupciones por captura de 1024 muestras? ¿Y con el diseño del Proyecto 2?**
   Una de fin de transferencia del DMA por captura (HAL además habilita la de media
   transferencia, cuyo callback está vacío y no hace nada). Con el diseño del Proyecto 2 harían
   falta 1024, una por muestra.

7. **¿Qué mediría la placa con 41 kHz? ¿Y con 30 kHz?**
   El alias es la distancia al múltiplo de fs más cercano:
   41 kHz → |41 − 40| = **1 kHz**. 30 kHz → |30 − 40| = **10 kHz**.
   Dibujo para 41 kHz: cada muestra avanza 41/40 de periodo, o sea 1/40 de periodo extra
   respecto a 1 kHz; los puntos caen sobre un seno lento de 1 kHz.

8. **¿Por qué la medición de frecuencia necesita histéresis y oscilación mínima? ¿Qué
   imprimiría con el potenciómetro sin ellas?**
   Cerca del nivel medio el ruido cruza varias veces en pocas muestras; contar todos los
   cruces daría una frecuencia absurdamente alta. La histéresis cuenta un cruce solo tras
   superar `mid + swing/8` y rearma solo bajo `mid − swing/8`. La oscilación mínima
   (`MIN_SWING_COUNTS`) evita medir ruido cuando no hay señal. Con el potenciómetro (DC con
   unos mV de ruido) y sin esas protecciones, imprimiría una frecuencia espuria de varios
   kHz en vez de `f: no period found`.

9. **La captura dura 25.6 ms. ¿Cuál es la frecuencia más baja con al menos dos cruces? ¿Cómo
   medir 10 Hz?**
   Hacen falta dos flancos de subida dentro de la ventana, es decir, al menos un periodo
   completo: f ≥ 1 / 25.6 ms ≈ 39 Hz (en la práctica, un poco por encima de 40 Hz).
   Para medir 10 Hz hay que alargar la ventana a unos 200 ms o más, de dos maneras:
   bajar fs (por ejemplo 5 kHz: `SAMPLE_PERIOD_TICKS = 3200`, `SAMPLE_RATE_HZ = 5000`, con lo
   que 1024 muestras duran 204.8 ms), o aumentar `ADC_BUFFER_SIZE` (por ejemplo 8192
   muestras = 16 KB de RAM, que caben).
