# Cómo funciona el ESC BLDC del agitador

**STM32F103C8T6 · Guía de lectura del firmware · Versión con retardo de 15° eléctricos**

**Sí, la conmutación diferida existe.** En régimen, una primera interrupción confirma el cruce por cero de la fase flotante. Calcula cuándo debería cambiar el paso, deja programado `TIM2->CCR4` y vuelve. El contador sigue corriendo. Cuando alcanza ese valor, una **segunda interrupción** ejecuta el cambio de fases. El temporizador determina el instante del evento. El código de la segunda interrupción escribe los GPIO y los registros PWM.

Si seguís las llamadas que llegan a `bldc_commutate()`, vas a encontrar **dos caminos válidos**. Durante los primeros cruces y cuando queda poco tiempo, el firmware todavía conmuta en la interrupción que detectó el cruce. En régimen estable puede hacerlo desde el compare.

| Qué querés seguir | Recorrido recomendado |
|---|---|
| ¿Dónde quedaron los 15°? | [Versión y evidencia](#version) · [Dos interrupciones y un ejemplo numérico](#retardo) |
| ¿Cómo pasa de quieto a regular RPM? | [Arranque del micro](#reset) · [Estados](#estados) · [Rampa senoidal](#arranque) |
| ¿Qué fase se activa y qué señal se lee? | [Seis pasos](#pasos) · [Detector de cruce](#cruce) |
| ¿Cómo sabe que va bien y qué hace si pierde el giro? | [Velocidad y enganche](#velocidad) · [PI](#pi) · [Pérdida de sincronismo y parada](#fallas) |
| ¿Por dónde entran los comandos y salen las mediciones? | [Comunicación y flash](#comunicacion) · [Diagnóstico y ensayos](#ensayos) |
| ¿Dónde abro el código? | [Mapa de interrupciones](#irq) · [Índice de archivos y variables](#mapa) |

<a id="version"></a>
## 1. Qué versión estás leyendo

La referencia de esta guía es **`b98e0a7` con el retardo habilitado y el objetivo en 15°**. Es la rama local `claude/conmutacion-30-cruce-cero-b87083`. El cambio `c9b3bd5` agregó el retardo y `b98e0a7` ajustó la detección de bloqueo y el reenganche. En el `main` local revisado (`21b3369`) sigue la [ruta inmediata](../firmware/Core/Src/motor_control.c#L238).

| Evidencia en el equipo | Qué permite afirmar |
|---|---|
| [`CMakeLists.txt`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/CMakeLists.txt#L121) de la rama con retardo | `ESC_COMM_DELAY` viene en `OFF`. Con la opción activa, `ESC_COMM_DELAY_DEG` admite de 0 a 30. |
| [`CMakePresets.json`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/CMakePresets.json#L45) | Los presets `Debug-Delay30` y `Release-Delay30` piden **30°**. |
| `build/Release-Delay30/CMakeCache.txt` y `build.ninja` de esa rama | En esa carpeta se configuró **15°**, con `ESC_COMM_DELAY=1`, `ESC_ZC_SAMPLED=1` y `ESC_COMM_DELAY_EXTRA_LAG_US=0`. |
| `firmware_esc_bldc_v1.elf` de esa misma carpeta | El ejecutable contiene el programador, la ruta del compare y el límite de **15°**. [Cómo se comprobó](#evidencia). |

**Consecuencia práctica.** Si volvés a configurar el preset tal como está escrito, puede quedar en 30°. Los 15° son una opción de esa compilación local. No forman parte de `ESCparams`, del protocolo ni de la configuración que guardás en flash con `SAVE_CONFIG`. Tampoco se puede deducir el contenido de la placa a partir del archivo de la PC.

Los enlaces de las rutinas apuntan a la línea correspondiente. Para los archivos que cambian entre versiones, abren la copia local de la rama con retardo en `.claude/worktrees/conmutacion-30-cruce-cero-b87083/`. Los archivos comunes se enlazan desde la raíz habitual. Si movés esa copia, al final hay [comandos de lectura por commit](#evidencia).

<a id="reset"></a>
## 2. Desde el reset hasta el primer comando

Empezá por [`Reset_Handler`](../firmware/Core/Startup/startup_stm32f103c8tx.s#L61). Llama a `SystemInit`, copia a RAM las variables inicializadas, pone a cero la sección `.bss`, ejecuta los inicializadores de C y salta a [`main`](../firmware/Core/Src/main.c#L68). A partir de ahí hay tres lugares de ejecución que conviene separar.

| Dónde corre | Qué lo despierta | Qué hace |
|---|---|---|
| Bucle principal | Sigue dando vueltas mientras el micro está encendido | Procesa comandos, decide transiciones, supervisa el giro y avanza los ensayos. |
| Interrupciones periódicas | SysTick, períodos de PWM, eventos de TIM4 | Dan la base de tiempo, muestrean comparadores, generan las senoidales o calculan el PI. |
| Interrupción programada para un paso | Coincidencia de `TIM2->CNT` con `CCR4` | Ejecuta **una** conmutación pendiente. El siguiente cruce tendrá que programar otra. |

### La inicialización que vale la pena leer

1. `HAL_Init()` y [`SystemClock_Config`](../firmware/Core/Src/main.c#L131) configuran el reloj. La CPU trabaja a 72 MHz. APB1 va a 36 MHz y los temporizadores de ese bus usan 72 MHz en esta configuración.
2. `main()` inicializa GPIO, TIM4, TIM2, TIM1, CRC, TIM3 y USART1. Arranca las capturas de TIM2 en CH1, CH2 y CH3 y llama a [`zc_sampler_init`](../firmware/Core/Src/zc_sampler.c#L100). Que una captura esté habilitada no significa que la aplicación use ese flanco para conmutar.
3. [`detect_motor`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L336) merece una pausa. Configura TIM1 y ejecuta tres tandas de espera y llamadas a `commutate()`. En este punto `app_state` vale `IDLE` y [`state_allows_commutation`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L215) solo admite `RUNNING` y `CLOSEDLOOP`. Por eso esas llamadas retornan sin avanzar el paso. El arranque real empieza más adelante con `foc_startup()`.
4. En el [`while (1)`](../firmware/Core/Src/main.c#L113) se llaman `handleState()` y `check_motor_status()`. También se alterna el LED cada 200 ticks de SysTick. No hay una espera activa hasta el próximo cruce.
5. La primera pasada de [`handleState`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/state_machine.c#L22) selecciona el transporte con `commInit()`, recupera los parámetros con `flash_config_init()` y aplica `update_all_esc()` y `updateAllMotorControl()`. Así se entiende por qué el `ARR` inicial de CubeMX puede ser distinto del que ves al funcionar.

En cada pasada se atiende la comunicación cuando transcurrieron al menos 5 ms, se actualizan el monitor de potencia y los ensayos, se despacha la telemetría si corresponde y se revisan los modos manuales. Todo esto ocurre **antes** del `switch (app_state)`. Los 5 ms son un intervalo de sondeo desde el bucle. El PI tiene su propio reloj de 2 ms.

<a id="estados"></a>
## 3. La máquina de estados siguiendo un RUN

Los nombres de los estados están en [`App_States_t`](../firmware/Core/Inc/state_machine.h#L35). Para reconstruir el recorrido, buscá también las asignaciones a `app_state` fuera de `state_machine.c`. Dos de las transiciones principales ocurren en `startup.c`.

```text
 IDLE ── RUN ──► FOC_STARTUP ── termina la rampa ──► RUNNING ◄────┐
                                                      │          │
                                        W consistente │          │
                                                      ▼          │
                                                    READY        │ pierde
                                                      │          │ consistencia
                                           prepara PI │          │
                                                      ▼          │
                                                  CLOSEDLOOP ────┘

 RUNNING o CLOSEDLOOP ── bloqueo ──► pausa de 500 ms ──► FOC_STARTUP
 RUNNING sin enganche durante 4,5 s ───────────────────► misma pausa
 STOP o ESTOP aceptado ────────────────────────────────► IDLE
```

| Estado | Qué mueve el motor | Quién decide la salida |
|---|---|---|
| `IDLE` | Espera una orden. `SET_SPEED_RPM` solo escribe la consigna. | El [caso `RUN`](../firmware/Core/Src/comm_protocol.c#L846) exige `IDLE`, reinicia los diagnósticos de cruce y llama a `foc_startup()`. |
| `FOC_STARTUP` | Tres PWM senoidales con frecuencia y amplitud programadas. | La interrupción de actualización de TIM4 termina la rampa y escribe `RUNNING`. El caso vacío en `handleState()` es intencional. |
| `RUNNING` | Seis pasos guiados por los cruces. En el arranque usa un duty fijo de transferencia. | El [bucle principal](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/state_machine.c#L113) ve `consistent_zero_crossing` y pasa a `READY`. También decide si debe reintentar. |
| `READY` | Es una transición breve. | [Reconfigura TIM4](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/state_machine.c#L163), inicializa el PI con el duty actual y escribe `CLOSEDLOOP`. |
| `CLOSEDLOOP` | Los cruces siguen eligiendo el instante de cada paso. El PI ajusta el duty. | `handleState()` vigila la pérdida de sincronismo y el bloqueo. |

Los ensayos también pueden llamar a `foc_startup()` desde `IDLE`. `CONFIG` aplica ajustes pendientes y vuelve a `IDLE`. `HARD_ERROR` llega a [`Error_Handler`](../firmware/Core/Src/main.c#L188), que deshabilita interrupciones y queda en un bucle. `STOPPED` aparece brevemente dentro de la parada de emergencia. `STARTUP` y `FINISH` figuran en el enumerado y en el `switch`, pero la secuencia normal de `RUN` no pasa por ellos. [Los tres modos de prueba](#ensayos) completan el enumerado.

<a id="arranque"></a>
## 4. Cómo arranca si todavía no hay cruces útiles

Con el rotor quieto, la fuerza contraelectromotriz (BEMF) no aporta una secuencia de cruces para guiarse. El firmware empieza imponiendo un campo giratorio. **`foc_startup()` es un nombre histórico.** El algoritmo es PWM senoidal trifásico en lazo abierto (SPWM). Durante esta etapa el ángulo sale de una tabla y de un reloj. No se miden corrientes de fase ni se calcula una transformación de Park.

### Qué hace cada interrupción

1. [`foc_startup`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/startup.c#L188) limpia el estado del control y la medición, pone la fase en cero, registra el tiempo inicial, elige los desfases según `direction` y arranca TIM4 en modo actualización.
2. [`configure_sine_timer`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/startup.c#L139) usa `PSC = 35`. El contador de TIM4 avanza a 2 MHz. Su `ARR` determina cada cuánto se actualiza el ángulo. TIM1 sigue generando la portadora PWM.
3. `TIM4_IRQHandler` → [`HAL_TIM_PeriodElapsedCallback`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/isr_callbacks.c#L61) → [`update_pwm_startup_foc`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/startup.c#L304). El progreso se calcula con los milisegundos transcurridos. Se interpolan frecuencia eléctrica y amplitud por separado.
4. [`write_sine_pwm`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/startup.c#L163) avanza tres posiciones en una tabla de **359** entradas. U usa el índice actual. V y W leen con desplazamientos de 120 y 239 posiciones, intercambiables según el sentido. Escala cada muestra por la amplitud y por `TIM1->ARR` y escribe los tres compares.

Con los [valores de fábrica](../firmware/Core/Inc/hard_config.h#L25), la rampa dura **3 s**, va de **2,09 a 9,28 Hz eléctricos** y de **20 a 100 % de amplitud**. Con dos pares de polos, 9,28 Hz equivalen a 278,4 RPM mecánicas si el rotor sigue al campo. Es la velocidad impuesta al campo, no una lectura de RPM del eje.

### La transferencia a seis pasos

Leé [las últimas líneas de la rampa](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/startup.c#L331) en orden. Se detienen las actualizaciones de TIM4 y se entra en una sección con interrupciones deshabilitadas. Se guarda el duty de transferencia, se deshabilita la etapa, se reinicia el PWM con compares en cero, se limpian los indicadores de captura de TIM2 y se abre la ventana de descarte inicial. Se marcan **las tres** `floating_*` en `true` y se pasa a `RUNNING`. En esta versión también arranca la vigilancia de bloqueo.

Con el PWM de fábrica a 18 kHz, `ARR = 72 000 000 / (2 × 18 000) = 2000` porque TIM1 cuenta hacia arriba y hacia abajo. Con ese `ARR` y `STARTUP_HANDOFF_DUTY = 450‰`, se guardan **900 cuentas**. La amplitud senoidal final del 100 % y el duty del 45 % pertenecen a etapas distintas. Todavía falta que llegue el primer cruce aceptado para aplicar un par de fases. La primera búsqueda admite las tres entradas. Después de aplicar el paso, queda una sola fase flotante.

<a id="pasos"></a>
## 5. Qué cambia físicamente al conmutar

En cada paso el driver habilita dos fases. Una recibe PWM y la otra queda habilitada con compare cero (LOW). La tercera se deja flotante, con su habilitación retirada, para observar su BEMF. Los comparadores externos entregan niveles digitales. El micro determina qué transición espera en qué entrada.

| Fase | PWM de TIM1 | Habilitación | Comparador por defecto | Código en `zero_crossing_handler` | Índice en `phase_measurements` |
|---|---|---|---|---|---|
| U | PA9 · CH2 | PB1 | PB10 · TIM2_CH3 | 2 | 2 |
| V | PA8 · CH1 | PB13 | PA1 · TIM2_CH2 | 3 | 1 |
| W | PA10 · CH3 | PA5 | PA0 · TIM2_CH1 | 1 | 0 |

Los pines se ven en [`main.h`](../firmware/Core/Inc/main.h#L85) y los nombres de fase y paso en [`basic_config.h`](../firmware/Core/Inc/basic_config.h#L11). El orden físico de las entradas es configurable. [`get_zc_channel_map`](../firmware/Core/Src/hard_config.c#L362) devuelve **índices de hardware desde cero**. El mapa de fábrica U/V/W es `2, 1, 0`. El código `1` que recibe el handler significa W, aunque el mapa se haya cambiado.

### La tabla que ejecuta el driver

| Paso | Constante | PWM | LOW | Flotante | Flanco esperado del comparador |
|---|---|---|---|---|---|
| 0 | `POS_UV` | U | V | W | ↓ descendente |
| 1 | `POS_UW` | U | W | V | ↑ ascendente |
| 2 | `POS_VW` | V | W | U | ↓ descendente |
| 3 | `POS_VU` | V | U | W | ↑ ascendente |
| 4 | `POS_WU` | W | U | V | ↓ descendente |
| 5 | `POS_WV` | W | V | U | ↑ ascendente |

Hay dos funciones privadas con nombre `commutate`. Para distinguirlas, mirá la firma y el archivo.

- En [`motor_control.c`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L253), `commutate(void)` comprueba el estado, pide avanzar un paso y arma el descarte posterior.
- En [`bldc_commutate`](../firmware/Core/Src/bldc_driver.c#L149), se incrementa el paso si `direction == 0` y se decrementa en caso contrario. [`safe_mod`](../firmware/Core/Src/utilities.c#L3) lo mantiene entre 0 y 5.
- En [`bldc_driver.c`](../firmware/Core/Src/bldc_driver.c#L44), `commutate(int8_t step)` implementa las seis filas. Pone los compares a cero, fija la polaridad de la próxima captura, actualiza `floating_*` y escribe las habilitaciones y los compares.

**Seguí una transición concreta.** Supongamos que ya estás en `POS_UV` y que el sentido es ascendente en la tabla. W está libre. Cuando se acepta W↓, en régimen se agenda el cambio. Durante la espera seguís en UV. Al vencer el compare se entra en `POS_UW`. U conserva el PWM, W pasa a LOW y V queda libre. El detector ahora espera V↑. El flanco W↓ disparó la decisión, pero la siguiente señal que interesa es otra.

Dos detalles de implementación explican lo que se ve al depurar. [`bldc_set_pwm`](../firmware/Core/Src/bldc_driver.c#L158) solo guarda `g_pwm_val`. En seis pasos, el driver toma ese valor al escribir el paso. Y [`PWM_STOP()`](../firmware/Core/Inc/bldc_driver.h#L9) escribe tres ceros, mientras que [`bldc_disable_power_stage`](../firmware/Core/Src/bldc_driver.c#L187) también baja las habilitaciones y limpia las marcas de fase flotante.

<a id="cruce"></a>
## 6. Cómo se detecta y se fecha el cruce por cero

Hay dos decisiones independientes al compilar. `ESC_ZC_SAMPLED` selecciona **cómo se detecta** y `ESC_COMM_DELAY` selecciona **cuándo se conmuta**. Ver actividad en TIM2 o encontrar un callback de captura no alcanza para identificar cuál de las dos decisiones tomó la compilación.

### Camino usado en el ejecutable de 15°

Abrí [`TIM1_CC_IRQHandler`](../firmware/Core/Src/zc_sampler.c#L109). Está definido directamente en `zc_sampler.c`. Si lo buscás solo en `stm32f1xx_it.c`, te perdés el detector principal.

1. TIM1 trabaja en PWM centrado, modo 1. `CCR4 = 1` produce el evento durante la cuenta descendente, cerca de cero, en el centro del tramo ON. Así se intenta tomar la muestra lejos de los flancos del PWM.
2. La ISR lee `GPIOA->IDR` y `GPIOB->IDR` y toma `TIM2->CNT` como marca temporal. Solo procesa el giro en `RUNNING` y `CLOSEDLOOP`. Si cambia el paso, recarga el mapa y reinicia los detectores.
3. Durante el *blanking* descarta las muestras y borra la historia. Después mira únicamente las fases marcadas como flotantes. La polaridad `CCxP` que el driver escribió en TIM2 le dice si espera terminar en cero o en uno.
4. Exige haber visto el nivel previo y después [dos muestras consecutivas](../firmware/Core/Inc/zc_sampler.h#L22) del nivel posterior. Si el nivel vuelve antes de confirmar, suma un `glitch`. Al confirmar llama a [`zero_crossing_handler`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L282) con la hora de la **primera** muestra posterior.

```text
Ejemplo de W descendente, muestras separadas un período PWM

Muestra                A       B       C       D       E
Nivel de W             1       0       1       0       0
Interpretación        pre    posible  ruido   post 1  post 2
                                               │       └─ se confirma ahora
                                               └───────── se usa esta marca
```

En este ejemplo, el cruce físico ocurre entre C y D. El firmware conoce la hora de D y recién decide en E. Esa diferencia explica por qué el compare se calcula desde una marca pasada.

### Camino alternativo por captura

Con `ESC_ZC_SAMPLED=0`, TIM2 captura el contador en `CCR1/2/3` al detectar el flanco configurado. `TIM2_IRQHandler` pasa por la HAL y llega a [`HAL_TIM_IC_CaptureCallback`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/isr_callbacks.c#L18). Se verifica el canal mapeado y la fase flotante, se lee el valor capturado y se llama al mismo `zero_crossing_handler()`. En [`tim.c`](../firmware/Core/Src/tim.c#L156) se configura `ICFilter = 15`. Ese 15 es un código de filtro de entrada, sin relación con los grados eléctricos.

Con muestreo habilitado, el callback de captura retorna enseguida salvo en `FREEWHEEL`. Las capturas siguen habilitadas y el módulo de velocidad también puede consultar un registro capturado como respaldo.

<a id="retardo"></a>
## 7. Los 15° y las dos interrupciones

### De dónde sale el tiempo de espera

Una vuelta eléctrica tiene seis sectores de 60°. Llamemos **T60** al tiempo entre dos cruces aceptados consecutivos de la secuencia, por ejemplo W↓ y V↑. Si la velocidad varía poco durante el sector, 15° equivalen a **un cuarto de T60**. La espera en microsegundos se acorta cuando el motor acelera.

En el modelo geométrico de seis pasos, el cruce está a mitad del sector de la fase flotante. El siguiente límite teórico queda 30° después del cruce. Por eso el código y el nombre del preset mencionan 30°. El objetivo elegido de 15° queda a mitad de camino entre el cruce y ese límite. Los 15° se cuentan **desde el cruce estimado**. Son grados eléctricos. Con dos pares de polos equivalen a 7,5° mecánicos.

```text
Referencia eléctrica       0°            +15°            +30°             +60°
                           │               │               │                │
                           cruce           objetivo        límite teórico   cruce siguiente
Tiempo relativo            0              T60/4           T60/2            T60
```

### Primera interrupción · aceptar, fechar y decidir

En [`zero_crossing_handler`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L282), si ya hay un compare pendiente, el nuevo evento se descarta antes de medir velocidad. También se rechazan los eventos dentro del *blanking*. Para cada cruce aceptado se incrementa el diagnóstico y se actualiza `last_zc_timestamp` en milisegundos. En W se conserva el sentido del flanco antes de que el driver pueda cambiarlo.

Las tres fases llegan a [`commutate_at_zc`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L262). La decisión esencial, simplificada para la compilación con retardo, es esta.

```c
if (!state_allows_commutation()) return;
if (comm_delay_schedule(zc_timestamp)) return;
bldc_commutate();
motor_control_arm_zc_blanking();
```

Ese segundo `return` sale de `commutate_at_zc()`. El handler todavía procesa la medición de la fase con el tiempo del cruce. **La primera ISR también alimenta la medición de velocidad y la vigilancia de giro.** No se queda esperando al compare.

En [`comm_delay_schedule`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/comm_delay.c#L137) se ejecuta el siguiente algoritmo.

1. [`track_interval`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/comm_delay.c#L97) resta marcas de TIM2 en 16 bits. Conserva una ventana circular de seis intervalos con suma acumulada. Desde cero hacen falta **siete cruces** para disponer de los seis intervalos.
2. Mientras llena la ventana, compara cada intervalo con el anterior. Cuando está completa usa la media. Si cae fuera de `[2/3, 3/2]` de la referencia, reinicia la ventana y el ángulo. El intervalo recién llegado inicia la nueva ventana.
3. Con la ventana llena incrementa el objetivo aplicado **1° por cruce** hasta 15°. Un ángulo de rampa pequeño puede seguir dando conmutación inmediata por falta de margen.
4. Calcula el retardo en ticks enteros. [`lag_ticks`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/comm_delay.c#L123) descuenta medio período de PWM en el modo muestreado, como estimación de la demora hasta la primera muestra posterior. También permite descontar un retardo extra configurado en microsegundos, aquí cero.
5. Si el retardo supera tres ticks, escribe `CCR4`, limpia `CC4IF` y vuelve a mirar `CNT`. Solo si faltan **más de tres ticks** marca `pending = 1` y habilita `CC4IE`. Si el objetivo ya pasó o está demasiado cerca, devuelve `false` para conmutar ahora.

```text
T60       = suma de los 6 intervalos / 6
delay     = piso(T60 × ángulo / 60) − lag
CCR4      = (marca_de_la_primera_muestra_post + delay) módulo 65536
restante  = diferencia con signo de 16 bits entre CCR4 y CNT actual
```

El segundo control de margen evita programar un evento que recién volvería a coincidir tras una vuelta del contador, unos 364 ms. La espera hasta confirmar el cruce ya transcurrió cuando se calcula `restante`. Restar otro período completo por la confirmación contaría dos veces ese tiempo.

### Segunda interrupción · cambiar las fases

```text
TIM2 alcanza CCR4                     ← hardware, compare interno sin salida a PB11
  └─ TIM2_IRQHandler
      └─ HAL_TIM_IRQHandler(&htim2)
          └─ HAL_TIM_OC_DelayElapsedCallback(TIM2, canal activo 4)
              └─ comm_delay_on_compare()
                  └─ motor_control_commutate_now()
                      └─ commutate()                    motor_control.c
                          ├─ bldc_commutate()
                          │   └─ commutate(step)         bldc_driver.c
                          └─ motor_control_arm_zc_blanking()
```

[La HAL](../firmware/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c#L3921) comprueba el flag, la habilitación y el modo del canal. El [callback del proyecto](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/isr_callbacks.c#L46) distingue TIM2_CH4 de TIM4_CH1. [`comm_delay_on_compare`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/comm_delay.c#L179) deshabilita la interrupción de ese canal, verifica y limpia `pending` y llama a [`motor_control_commutate_now`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L276). Allí se vuelve a comprobar que el estado permita conmutar.

`TIM2_CH4` está en modo *frozen*, sin salida al pin. **El hardware genera el evento y la CPU hace la conmutación.** Entre ambos existe la latencia de entrada y ejecución de la ISR. Además, [la HAL habilita la precarga de los compares PWM de TIM1](../firmware/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c#L4244). Las escrituras en las habilitaciones GPIO y la actualización efectiva de los compares PWM pueden verse en momentos distintos. Los 15° son el objetivo del programador. Para saber el ángulo físico efectivo hace falta medirlo.

### Ejemplo completo con 1500 RPM

Supongamos velocidad constante, dos pares de polos, PWM de 18 kHz y la rampa de ángulo ya en 15°. Los números son ilustrativos.

| Magnitud | Cálculo | Resultado |
|---|---|---|
| Frecuencia eléctrica | 1500 / 60 × 2 | 50 Hz |
| Período eléctrico | 1 / 50 | 20 ms |
| Tick de TIM2 | 72 MHz / (399 + 1) | 180 kHz, 5,556 µs por tick |
| T60 | 20 ms / 6 | 3,333 ms = 600 ticks |
| Objetivo desde el cruce físico estimado | 600 × 15 / 60 | 150 ticks = 833,3 µs |
| Compensación de muestreo | medio período PWM | 5 ticks = 27,8 µs |
| Retardo desde la primera muestra posterior | 150 − 5 | **145 ticks** |

```text
TIM2->CNT     9995         10000           10010                      10145
                │            │               │                          │
                ZC estimado  post 1          post 2, confirma           compare
                             └────────────── 145 ticks ─────────────────┘
                                             └──── quedan 135 ticks ────┘
```

Si al confirmar se lee `CNT = 10010`, se programa **`CCR4 = 10145`**. Quedan 135 ticks, unos 750 µs antes del evento, sin contar el tiempo de ejecución del código. A 3000 RPM, T60 baja a 300 ticks y el retardo programado baja a 70 ticks con el mismo PWM. El objetivo sigue siendo 15°.

### Cuándo vuelve a ser reactiva

| Situación | Qué hace el firmware |
|---|---|
| Todavía faltan intervalos, se perdió la regularidad o queda poco margen | Cambia de paso dentro de la ISR que aceptó el cruce. Suma `immediate`. |
| El compare pudo programarse | Suma `scheduled` y deja el paso actual hasta el evento de TIM2. |
| Aparece otro cruce mientras hay uno pendiente | Suma `ignored_zc` y lo ignora. No reemplaza el compare. |
| Se reinicia el control | [`comm_delay_reset`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/comm_delay.c#L65) cancela CC4, limpia el pendiente y olvida el historial. |

**Retardo y blanking están a lados opuestos de la conmutación.** El primero espera antes de cambiar el paso. El segundo descarta transitorios después del cambio. [`motor_control_arm_zc_blanking`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L243) guarda el contador al conmutar. Con historial completo y ángulo mayor que cero, [`comm_delay_limit_blanking`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/comm_delay.c#L187) acota la ventana configurada a T60/4. El valor de fábrica es 0 µs. El límite no agrega una ventana si estaba desactivada.

<a id="velocidad"></a>
## 8. Cómo obtiene las RPM y decide que hay sincronismo

Un mismo cruce alimenta tres cálculos. Cada uno conserva su propia historia.

| Pregunta | Qué intervalos toma | Resultado |
|---|---|---|
| ¿Ya puedo retrasar un paso? | Seis intervalos consecutivos entre cruces de cualquier fase, de unos 60° cada uno | `interval_count`, `angle_deg` y T60 en `comm_delay.c` |
| ¿Puedo pasar de `RUNNING` a `READY`? | Cuatro intervalos entre cruces sucesivos de W, de unos 180° cada uno | `consistent_zero_crossing` |
| ¿Tiene el PI una velocidad válida? | Dos intervalos por fase y comparación entre fases | `speed_measurement_ready`, consultada por `speed_sensor_is_ready()` |

No hay una condición que exija estar en `CLOSEDLOOP` para empezar a retrasar. El programador puede adquirir su historial en `RUNNING`. Del mismo modo, al entrar en `CLOSEDLOOP` el cálculo de velocidad todavía puede no estar listo.

### El chequeo de W

[`speed_sensor_handle_W_measurement`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/speed_sensor.c#L320) guarda el instante de cada cruce de W y el sentido de su flanco. Con cuatro intervalos calcula su media. Para una media mayor de 20 ticks, comprueba que cada período esté dentro de ±25 %. Si aprueba, levanta `consistent_zero_crossing` y registra la hora. Los flancos se guardan para diagnóstico. La prueba numérica compara duraciones.

Con el ejemplo anterior, una secuencia W↓ → V↑ → U↓ → W↑ ocupa tres sectores. Por eso el período de W esperado es **1800 ticks**, aunque T60 valga 600. Cuatro intervalos de W requieren cinco cruces de W partiendo de cero.

### El consenso de velocidad

1. [`speed_sensor_process_phase_measurement`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/speed_sensor.c#L79) calcula el período de cada fase salvando la vuelta del contador. Acepta períodos estrictamente entre 50 y 50000 ticks. Compara los dos últimos períodos válidos con su media, con tolerancia del 25 %.
2. En `CLOSEDLOOP`, de cada dos cruces de W, el segundo que llega al contador de [`speed_sensor_handle_consensus`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/speed_sensor.c#L380) dispara [`calculate_consensus_speed`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/speed_sensor.c#L156). Si hay una sola fase consistente, se acepta. Si hay dos o tres, exige al menos dos dentro del 15 % de la media.
3. Con consenso se filtra el período. Sin consenso existe un cálculo de respaldo con la captura de W. Puede haber un valor en `filtered_speed` aunque el PI siga esperando una medición válida. Los umbrales y tamaños están en [`speed_sensor.h`](../firmware/Core/Inc/speed_sensor.h#L5).
4. [`period_to_rpm`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/speed_sensor.c#L272) convierte el período de media vuelta eléctrica a RPM mecánicas.

```text
RPM = frecuencia_TIM2 × 30 / (período_de_fase_en_ticks × pares_de_polos)
    = 180000 × 30 / (1800 × 2)
    = 1500
```

El factor 30 viene de dividir los 60 segundos de un minuto por dos cruces de la misma fase en una vuelta eléctrica. Si usás T60 en esa fórmula obtenés el triple de las RPM reales. También es fácil confundirse con `get_actual_speed()`, que devuelve el período filtrado. Para leer RPM directamente está `speed_sensor_get_speed_rpm()`.

<a id="pi"></a>
## 9. Qué hace el PI cada 2 ms

En `READY`, TIM4 cambia de tarea. Se carga `PSC = 2`, `ARR = 47999` y `CCR1 = 47999`. A régimen, `72 MHz / 3 / 48000 = 500 Hz`. [`motor_control_timer_start`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L441) habilita el contador y su interrupción CC1 sin habilitar la salida de pin. PB6 se comparte con la comunicación o el monitor de potencia.

```text
SET_SPEED_RPM ─► speed_setpoint_rpm ─► rampa ─► referencia ─┐
                                                             ├─► PI ─► g_pwm_val
Cruces ─► períodos por fase ─► consenso ─► RPM medidas ───────┘              │
                                                                            ▼
Cruce aceptado ─► decisión de tiempo ─► avance de paso ─────────► driver lee el duty
```

**Dos relojes gobiernan el mismo motor.** El PI decide cuánto PWM pedir. La secuencia de BEMF y el compare deciden cuándo seleccionar el siguiente par de fases. En marcha normal, una actualización de `g_pwm_val` y una escritura de `TIM1->CCRx` pueden ocurrir en instantes distintos.

- **Entrada al lazo.** [`motor_control_prepare_closed_loop`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L191) toma la medición disponible y el PWM actual. Con rampa activa parte de las RPM medidas y sin rampa parte del objetivo. [`rpm_pi_prepare_bumpless`](../firmware/Core/Src/rpm_pi_controller.c#L54) inicializa el integrador aproximadamente en `salida_actual − Kp × error` para que el término proporcional no provoque un salto al tomar el control.
- **Cada compare de TIM4_CH1.** [`pi_control`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L401) consulta primero si el ensayo de escalón está imponiendo el PWM. Si no, exige `speed_sensor_is_ready()`. Recién entonces avanza la referencia y calcula el PI.
- **Rampa.** [`advance_speed_reference`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L132) limita el cambio hacia la consigna. Con 500 RPM/s y 2 ms, avanza 1 RPM por actualización válida. Con `SPEED_RAMP = 0` salta al objetivo. Esta rampa de referencia es independiente de la rampa SPWM y de la rampa angular de 1° por cruce.
- **Control.** [`rpm_pi_step`](../firmware/Core/Src/rpm_pi_controller.c#L75) usa error directo en RPM e integración trapezoidal. Guarda el estado en punto fijo Q16.16 y el coeficiente `Ki × Δt / 2` en Q30. Limita el integral según lo que permite la salida después de sumar P. La escala interna es [100 a 2000 cuentas](../firmware/Core/Inc/rpm_pi_controller.h#L7), equivalente a 5–100 %, y al final se convierte al `ARR` activo. `KD` solo admite cero.

```text
e[k] = referencia[k] − RPM[k]
P[k] = Kp × e[k]
I[k] = limitar(I[k−1] + Ki × 0,002 / 2 × (e[k] + e[k−1]), 100 − P[k], 2000 − P[k])
u[k] = limitar(P[k] + I[k], 100, 2000)
PWM  = redondear(u[k] × ARR_activo / 2000)       aproximación sin detalle de punto fijo
```

<a id="fallas"></a>
## 10. Qué ocurre si deja de girar, pierde sincronismo o recibe STOP

| Situación | Cómo se detecta | Respuesta |
|---|---|---|
| Un chequeo de W falla en lazo cerrado | [Chequeo de W](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/speed_sensor.c#L356) fuera de tolerancia | Si hubo un chequeo correcto hace menos de 250 ms, conserva el enganche. El plazo se mide desde el último éxito y se evalúa al fallar un chequeo. |
| Se pierde la consistencia y aún hay cruces | `consistent_zero_crossing == 0` en `CLOSEDLOOP` | [Vuelve a `RUNNING`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/state_machine.c#L151). Si el duty supera el de transferencia, lo baja a ese valor. Si ya era menor, lo conserva. Cuando vuelve la consistencia, pasa por `READY` y prepara el PI de nuevo. |
| Desaparecen los cruces | [`check_motor_status`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L368) controla cada 25 ms. Exige tres comprobaciones consecutivas con más de 200 ms desde el último cruce aceptado. | Declara `motor_stalled`. Se pone el PWM a cero, se cuenta un reinicio y se espera 500 ms antes de volver a `foc_startup()`. |
| Hay actividad pero no se logra el enganche | En `RUNNING` transcurren 4500 ms sin pasar a `READY` | Se aplica la misma pausa y se reintenta la rampa. |

En esta versión, [`motor_control_start_stall_watch`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L360) empieza a contar al entrar en `RUNNING` desde la rampa y **cualquier fase aceptada** renueva el tiempo. Por eso, si el rotor no produce ni un cruce, el reintento puede comenzar alrededor de 0,75–0,78 s después de la transferencia, suponiendo un bucle sin demoras adicionales. La pausa se representa con la variable [`restart_pending`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/state_machine.c#L89) de `handleState()`, sin agregar un estado al enumerado.

En el [`main` anterior](../firmware/Core/Src/motor_control.c#L238) se refrescaba el tiempo solo en W. Sin una primera marca válida podía intervenir la espera larga de `RUNNING`. Los cambios de vigilancia y reenganche pertenecen a `b98e0a7` y se aplican también si se compila esa rama con el retardo deshabilitado.

### Paradas pedidas por el host

Los casos [`STOP` y `ESTOP`](../firmware/Core/Src/comm_protocol.c#L853) abortan los ensayos, detienen los modos manuales y llaman a [`stop_motor`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c#L420). `STOP` valida los estados permitidos y usa modo 0. `ESTOP` usa modo 1 y escribe `STOPPED` antes de apagar. En ambos caminos se deshabilita la etapa, se borra el duty, se reinicia el control y se termina en `IDLE`. El comentario “gradual stop” del modo 0 no se traduce en una rampa de frenado en esa función.

<a id="irq"></a>
## 11. Mapa de interrupciones

La [tabla de vectores](../firmware/Core/Startup/startup_stm32f103c8tx.s#L132) contiene el nombre de entrada de cada IRQ. En general, el handler llama a la HAL, que identifica la causa y llama al callback de la aplicación. La excepción importante es TIM1_CC, que tiene su handler propio. La prioridad numérica menor tiene preferencia.

| Evento | Prioridad | Entrada y destino |
|---|---|---|
| TIM1 CC4 | 0 | [`TIM1_CC_IRQHandler`](../firmware/Core/Src/zc_sampler.c#L109) → muestreo de comparadores por período PWM. |
| TIM2 CC1/2/3 | 0 | [`TIM2_IRQHandler`](../firmware/Core/Src/stm32f1xx_it.c#L208) → HAL → [`HAL_TIM_IC_CaptureCallback`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/isr_callbacks.c#L18) → captura alternativa o diagnóstico en rueda libre. |
| TIM2 CC4 | 0 | Mismo vector TIM2 → HAL → [`HAL_TIM_OC_DelayElapsedCallback`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/isr_callbacks.c#L46) → `comm_delay_on_compare()`. |
| TIM3 | 0 | [`TIM3_IRQHandler`](../firmware/Core/Src/stm32f1xx_it.c#L222) → HAL. CubeMX lo inicializa. La ruta de seis pasos usa TIM1 y GPIO para las fases. |
| TIM4 update | 1 | [`TIM4_IRQHandler`](../firmware/Core/Src/stm32f1xx_it.c#L236) → [`HAL_TIM_PeriodElapsedCallback`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/isr_callbacks.c#L61) → SPWM de arranque o manual. |
| TIM4 CC1 | 1 | Mismo vector TIM4 → callback de output compare → `pi_control()` solo en `CLOSEDLOOP`. |
| USART1 | 0 | [`USART1_IRQHandler`](../firmware/Core/Src/stm32f1xx_it.c#L250) → HAL → [`HAL_UART_RxCpltCallback`](../firmware/Core/Src/comm_transport.c#L130) → buffer circular. |
| USB FS | 3 | [`USB_LP_CAN1_RX0_IRQHandler`](../firmware/Core/Src/stm32f1xx_it.c#L264) → HAL PCD → pila USB → [`CustomHID_OutReport`](../firmware/Core/Src/usbd_customhid_if.c#L42). |
| SysTick | 15 | [`SysTick_Handler`](../firmware/Core/Src/stm32f1xx_it.c#L187) incrementa `led_tick` y el tick de la HAL que usa `HAL_GetTick()`. |

**Tres comparaciones fáciles de confundir.** TIM1_CH4 determina cuándo **mirar**, TIM2_CH4 cuándo **conmutar** y TIM4_CH1 cuándo **regular**. TIM1_CC y TIM2 tienen igual prioridad de interrupción. Si vence el compare mientras corre el muestreo, el evento puede quedar pendiente hasta que termine esa ISR. Las secciones con interrupciones deshabilitadas también pueden sumar latencia.

<a id="comunicacion"></a>
## 12. Del comando de la PC a la RAM y la flash

### Transporte y protocolo

[`commInit`](../firmware/Core/Src/comm.c#L26) llama a [`comm_transport_init`](../firmware/Core/Src/comm_transport.c#L34). PB8 se lee una vez al iniciar. Alto o abierto selecciona USB FS Custom HID en PA11/PA12. Bajo selecciona USART1 en PB6/PB7 a 115200, 8N1. La elección permanece hasta el próximo arranque.

- **USB.** `CustomHID_OutReport()` entrega un informe a `comm_transport_receive_usb_report()`. Hay lugar para un informe pendiente. `process_usb()` copia y libera ese lugar antes de procesar el mensaje.
- **UART.** La interrupción coloca bytes en un buffer circular y rearma la recepción. `process_uart()` extrae los bytes y arma grupos de 64.
- **Ambos.** `processUartData()` llama a `comm_transport_process()` incluso en USB. Los dos caminos llegan a [`handle_frame`](../firmware/Core/Src/comm_transport.c#L48) → [`comm_protocol_handle_frame`](../firmware/Core/Src/comm_protocol.c#L1040) → [`execute_request`](../firmware/Core/Src/comm_protocol.c#L766). El último es el `switch` que tiene los efectos reales de cada orden. `process_speed_command()` devuelve cero y `handleCommandEffects()` está vacío en esta versión.

La [trama](../firmware/COMM_PROTOCOL.md) tiene 64 bytes, con enteros multibyte en *little-endian*. El encabezado ocupa 0–9 y contiene `EC B1`, versión `01`, tipo, secuencia, operación, parámetro, estado y longitud. Los bytes 10–61 contienen hasta 52 bytes de datos y 62–63 llevan el CRC16-CCITT-FALSE de 0–61. Las constantes están en [`comm_protocol.h`](../firmware/Core/Inc/comm_protocol.h#L7).

**Ejemplo.** [`SET_SPEED_RPM`](../firmware/Core/Src/comm_protocol.c#L872) recibe dos bytes. Para 1500 RPM son `DC 05`. Si la consigna está en rango escribe `speed_setpoint_rpm`. En reposo hace falta `RUN` para arrancar. En lazo cerrado, el próximo cálculo válido del PI toma esa consigna a través de la rampa.

### Parámetros activos y persistentes

| Operación | Dónde seguirla | Efecto |
|---|---|---|
| Recuperar al encender | [`flash_config_init`](../firmware/Core/Src/flash_config.c#L464) y [`find_active_page`](../firmware/Core/Src/flash_config.c#L390) | Lee las dos páginas reservadas, valida bloques y elige el válido con mayor contador de escrituras. Si no hay uno válido, carga valores de fábrica. |
| Consultar | [`get_config`](../firmware/Core/Src/comm_protocol.c#L286) | Serializa el valor activo. Las ganancias de RPM viajan en centésimas y se guardan como `float` en RAM. |
| Cambiar o restaurar | [`set_config`](../firmware/Core/Src/comm_protocol.c#L360) y [`reset_config`](../firmware/Core/Src/comm_protocol.c#L472) | Modifican `current_esc_params` y marcan cambios pendientes. |
| Aplicar | [`apply_config_change`](../firmware/Core/Src/comm_protocol.c#L247) | En lazo cerrado actualiza ganancias y rampa o trata el PWM específicamente. Otras opciones pasan por `CONFIG` o requieren reposo. |
| Guardar | [`save_config`](../firmware/Core/Src/comm_protocol.c#L445) → [`flash_config_save`](../firmware/Core/Src/flash_config.c#L491) | `SAVE_CONFIG` exige `IDLE`. Escribe en la página alterna con contador y CRC de bloque. |

La configuración V7 ocupa 68 bytes. Al leer V6, el espacio antes reservado pasa a representar el duty de transferencia y se inicializa en 450‰. Los parámetros de arranque y *blanking* se ajustan en reposo. El mapa de cruces también admite cambios en `FREEWHEEL`.

Hay una diferencia concreta entre restaurar todos los valores y restaurar solo Kp. [`set_default_esc_params`](../firmware/Core/Src/hard_config.c#L25) toma `ESC_DEFAULT_KP_RPM = 1,00`. El [reset individual de Kp](../firmware/Core/Src/comm_protocol.c#L492) utiliza `DEFAULT_KP_CENTI = 28`, que da **0,28**. Para saber con qué ganancia está regulando una sesión, consultá el valor activo.

<a id="ensayos"></a>
## 13. Medición de bus, diagnóstico y ensayos

**Potencia.** [`power_monitor_init`](../firmware/Core/Src/power_monitor.c#L349) habilita el INA219 solo con transporte USB. Detiene USART1 conservando su remapeo, porque quitarlo haría que USART1 volviera a los pines de TIM1. Usa PB6/PB7 como GPIO de drenador abierto para I²C por software. [`power_monitor_process`](../firmware/Core/Src/power_monitor.c#L369) intenta leer shunt y tensión del bus cada 20 ms cuando el sensor está presente. Publica tensión en mV, corriente en µA e indicadores de validez. Esta corriente pertenece al bus de continua. El control de RPM no dispone de corrientes individuales de U, V y W.

**Telemetría.** [`process_logging_queue`](../firmware/Core/Src/comm.c#L107) toma las variables suscritas y envía eventos con valor, tiempo, lectura cruda, indicadores y paso de conmutación. En el evento de corriente se usan mA. En `GET_STATUS` son µA. El duty se expresa en diezmilésimas, así que 4500 significa 45 %.

| Modo | Entrada al código | Qué hace |
|---|---|---|
| `SINE_DRIVE` | [`sine_drive_start_or_update`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/startup.c#L199) | Reutiliza el generador senoidal a frecuencia y amplitud indicadas. No hace la transferencia automática. |
| `STEP_TEST` | [`step_test_apply`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/startup.c#L261) → [`bldc_apply_step`](../firmware/Core/Src/bldc_driver.c#L168) | Aplica un único paso fijo con el duty pedido. Tanto este modo como el senoidal vuelven a `IDLE` si pasan más de 1500 ms sin renovación. |
| `FREEWHEEL` | [`zc_diag_freewheel_start`](../firmware/Core/Src/zc_diag.c#L89) → [`zc_diag_handle_tim2_capture`](../firmware/Core/Src/zc_diag.c#L140) | Deshabilita la etapa y observa la secuencia de comparadores por captura TIM2. Alterna el flanco esperado y permite consultar un informe. |
| Detección del mapa | [`zc_diag_auto_detect`](../firmware/Core/Src/zc_diag.c#L391) | Desde `IDLE` excita cada fase y compara los niveles de los tres canales. Devuelve el mapa detectado y el activo por separado. Aplicar y guardar el mapa son operaciones independientes. |
| `LOAD_SWEEP` · `0x60` | [`load_sweep_process`](../firmware/Core/Src/load_sweep.c#L333) | Controla la consigna por escalones o rampa, espera estabilización y acumula ventanas de RPM, duty, tensión y corriente. Guarda hasta 128 puntos en RAM con medidas de dispersión. |
| `STEP_RESPONSE` · `0x61` | [`step_response_process`](../firmware/Core/Src/step_response.c#L200) y [`step_response_isr_tick`](../firmware/Core/Src/step_response.c#L244) | Llega al punto de operación con PI. Durante la captura fija `u0`, pasa a `u1` y registra 256 muestras de RPM a intervalos de `2 ms × sample_div`. Al devolver el control prepara el PI con el duty sostenido. |

En `STEP_RESPONSE` se abre el lazo **de velocidad**. La conmutación sensorless continúa. Es distinto de fijar un sector con `STEP_TEST`. Los dos ensayos automáticos tienen su propia secuencia interna y, una vez en la fase de medición o movimiento, vigilan la salida del lazo y los reinicios. Mientras están activos el protocolo restringe las órdenes incompatibles y conserva las de parada, consulta y registro.

<a id="mapa"></a>
## 14. Índice para volver al código

En `firmware/Core/Inc` están los contratos, tipos, constantes y macros. En `firmware/Core/Src` está la implementación. Si un símbolo es `static` buscá sus usos en el mismo `.c`. Si es un callback de HAL, la llamada puede estar en `Drivers` y la implementación en `Core/Src`.

| Si querés ubicar… | Implementación | Declaraciones y parámetros |
|---|---|---|
| Inicio, pines, reloj | [`main.c`](../firmware/Core/Src/main.c) · [`gpio.c`](../firmware/Core/Src/gpio.c) · [`system_stm32f1xx.c`](../firmware/Core/Src/system_stm32f1xx.c) · [`stm32f1xx_hal_msp.c`](../firmware/Core/Src/stm32f1xx_hal_msp.c) | [`main.h`](../firmware/Core/Inc/main.h) · [`gpio.h`](../firmware/Core/Inc/gpio.h) |
| Configuración y despacho de IRQ | [`tim.c`](../firmware/Core/Src/tim.c) · [`stm32f1xx_it.c`](../firmware/Core/Src/stm32f1xx_it.c) · [`isr_callbacks.c`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/isr_callbacks.c) | [`tim.h`](../firmware/Core/Inc/tim.h) · [`stm32f1xx_it.h`](../firmware/Core/Inc/stm32f1xx_it.h) · [`stm32f1xx_hal_conf.h`](../firmware/Core/Inc/stm32f1xx_hal_conf.h) |
| Estados y reintentos | [`state_machine.c`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/state_machine.c) | [`state_machine.h`](../firmware/Core/Inc/state_machine.h) |
| Senoidal y transferencia | [`startup.c`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/startup.c) | [`startup.h`](../firmware/Core/Inc/startup.h) · [`hard_config.h`](../firmware/Core/Inc/hard_config.h) |
| Secuencia de fases | [`bldc_driver.c`](../firmware/Core/Src/bldc_driver.c) · [`utilities.c`](../firmware/Core/Src/utilities.c) | [`basic_config.h`](../firmware/Core/Inc/basic_config.h) · [`bldc_driver.h`](../firmware/Core/Inc/bldc_driver.h) · [`utilities.h`](../firmware/Core/Inc/utilities.h) |
| Detección, descarte y decisión | [`zc_sampler.c`](../firmware/Core/Src/zc_sampler.c) · [`motor_control.c`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/motor_control.c) | [`zc_sampler.h`](../firmware/Core/Inc/zc_sampler.h) · [`motor_control.h`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Inc/motor_control.h) |
| Compare diferido y contadores | [`comm_delay.c`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/comm_delay.c) | [`comm_delay.h`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Inc/comm_delay.h) |
| RPM y control | [`speed_sensor.c`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/speed_sensor.c) · [`rpm_pi_controller.c`](../firmware/Core/Src/rpm_pi_controller.c) | [`speed_sensor.h`](../firmware/Core/Inc/speed_sensor.h) · [`rpm_pi_controller.h`](../firmware/Core/Inc/rpm_pi_controller.h) |
| Transporte, protocolo y logs | [`comm.c`](../firmware/Core/Src/comm.c) · [`comm_transport.c`](../firmware/Core/Src/comm_transport.c) · [`comm_protocol.c`](../firmware/Core/Src/comm_protocol.c) | [`comm.h`](../firmware/Core/Inc/comm.h) · [`comm_transport.h`](../firmware/Core/Inc/comm_transport.h) · [`comm_protocol.h`](../firmware/Core/Inc/comm_protocol.h) |
| USART y USB | [`usart.c`](../firmware/Core/Src/usart.c) · [`usb_device.c`](../firmware/Core/Src/usb_device.c) · [`usbd_customhid_if.c`](../firmware/Core/Src/usbd_customhid_if.c) · [`usbd_conf.c`](../firmware/Core/Src/usbd_conf.c) · [`usbd_desc.c`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Src/usbd_desc.c) | [`usart.h`](../firmware/Core/Inc/usart.h) · [`usb_device.h`](../firmware/Core/Inc/usb_device.h) · [`usbd_customhid_if.h`](../firmware/Core/Inc/usbd_customhid_if.h) · [`usbd_conf.h`](../firmware/Core/Inc/usbd_conf.h) · [`usbd_desc.h`](../firmware/Core/Inc/usbd_desc.h) |
| Configuración, migraciones y CRC de flash | [`hard_config.c`](../firmware/Core/Src/hard_config.c) · [`flash_config.c`](../firmware/Core/Src/flash_config.c) · [`crc.c`](../firmware/Core/Src/crc.c) | [`hard_config.h`](../firmware/Core/Inc/hard_config.h) · [`flash_config.h`](../firmware/Core/Inc/flash_config.h) · [`crc.h`](../firmware/Core/Inc/crc.h) |
| INA219 y diagnóstico de BEMF | [`power_monitor.c`](../firmware/Core/Src/power_monitor.c) · [`zc_diag.c`](../firmware/Core/Src/zc_diag.c) | [`power_monitor.h`](../firmware/Core/Inc/power_monitor.h) · [`zc_diag.h`](../firmware/Core/Inc/zc_diag.h) |
| Barrido y respuesta al escalón | [`load_sweep.c`](../firmware/Core/Src/load_sweep.c) · [`step_response.c`](../firmware/Core/Src/step_response.c) | [`load_sweep.h`](../firmware/Core/Inc/load_sweep.h) · [`step_response.h`](../firmware/Core/Inc/step_response.h) |
| Soporte de biblioteca C y memoria | [`syscalls.c`](../firmware/Core/Src/syscalls.c) · [`sysmem.c`](../firmware/Core/Src/sysmem.c) | Fuera del control del motor |

### Cómo comprobar qué está pasando en una ejecución

| Pregunta | Dato útil | Cómo interpretarlo |
|---|---|---|
| ¿Qué detector usa? | [`GET_STATUS`](../firmware/Core/Src/comm_protocol.c#L806), byte 49 del **payload**, bit 7 | 1 indica muestreo por PWM y 0 captura por flanco. Este bit no informa el retardo. |
| ¿Hay cruces y son regulares? | Payload 33–40 y 41–48 | Cruces, falsas confirmaciones, chequeos W correctos y fallidos, y los últimos cuatro períodos de W. Los cuatro bits bajos de 49 identifican el flanco final de cada período. |
| ¿En qué estado está? | Payload 0, 2, 3 y 31–32 | Estado, bloqueo, consistencia de W y cantidad de reinicios. |
| ¿El PI persigue la consigna? | Payload 4–7, 26–29 | Consigna, RPM medidas, referencia limitada y duty solicitado. |
| ¿Se están programando compares? | `comm_delay_diag.scheduled` e `immediate` | Observá cuál aumenta entre dos lecturas. `scheduled` cuenta programaciones, incluso si después se cancela alguna. |
| ¿Qué ángulo y período estima? | `comm_delay_diag.angle_deg`, `t60_ticks` y `delay_ticks` | El ángulo refleja la rampa. `delay_ticks` conserva el último retardo programado. Un valor viejo por sí solo no demuestra que el paso actual haya sido diferido. |
| ¿Se cae el promedio o llegan cruces duplicados? | `comm_delay_diag.unlocks` e `ignored_zc` | El primero cuenta pérdidas de una ventana ya completa. El segundo cuenta eventos rechazados con un compare pendiente. |

`comm_delay_diag` está definido en [`comm_delay.h`](../.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/Core/Inc/comm_delay.h) y se consulta en el depurador. No viaja en `GET_STATUS`. Sus contadores saturan en 65535 y `comm_delay_reset()` no los pone en cero. Para verificar el tiempo real sin detener la CPU, la observación decisiva es comparar el flanco de la fase flotante y el cambio de las habilitaciones en una misma captura. Un punto de interrupción altera precisamente el tiempo que querés medir.

<a id="evidencia"></a>
## 15. Cómo repetir la comprobación de los 15°

Desde la raíz del repositorio, estos comandos de lectura permiten ver la versión estudiada aunque la rama abierta sea otra.

```powershell
git branch --contains b98e0a7
git diff 21b3369 b98e0a7 -- firmware/Core/Src/motor_control.c
git show b98e0a7:firmware/Core/Src/comm_delay.c
git show b98e0a7:firmware/Core/Src/isr_callbacks.c
git show b98e0a7:firmware/Core/Src/state_machine.c
```

Para reproducir la configuración de 15° en la rama con retardo, desde su carpeta `firmware/` la línea de configuración es `cmake --preset Release-Delay30 -DESC_COMM_DELAY=ON -DESC_COMM_DELAY_DEG=15 -DESC_COMM_DELAY_EXTRA_LAG_US=0 -DESC_ZC_SAMPLED=ON`. La opción explícita de 15° reemplaza los 30° del preset. Esta línea cambia la configuración local de CMake. Las comprobaciones que siguen son de solo lectura.

El ángulo concreto se comprobó además sobre el ejecutable que estaba en el equipo. Estos archivos de compilación son locales y pueden cambiar al recompilar.

```powershell
$build = '.claude/worktrees/conmutacion-30-cruce-cero-b87083/firmware/build/Release-Delay30'
$elf = Join-Path $build 'firmware_esc_bldc_v1.elf'
Select-String -Path "$build/CMakeCache.txt" -Pattern '^ESC_(COMM_DELAY|ZC_SAMPLED)'
Select-String -Path "$build/build.ninja" -Pattern 'ESC_COMM_DELAY_DEG=' | Select-Object -First 1
Get-FileHash -Algorithm SHA256 $elf
arm-none-eabi-nm -n $elf | Select-String 'comm_delay|commutate_at_zc|angle_deg'
arm-none-eabi-objdump --disassemble=comm_delay_schedule $elf
arm-none-eabi-objdump --disassemble=commutate_at_zc $elf
arm-none-eabi-objdump --disassemble=HAL_TIM_OC_DelayElapsedCallback $elf
```

El ELF revisado tenía SHA-256 `E93E442621150A8ECC2AC1FD8276D4D7969E30E282B31310E8F3FFE9D08BABF7`. En ese archivo se observaron estas instrucciones.

| Dirección | Evidencia |
|---|---|
| `0x08003F84` | `commutate_at_zc` llama a `comm_delay_schedule`. Si devuelve verdadero, salta la llamada inmediata a `bldc_commutate`. |
| `0x08009B16` | `cmp r5, #14` seguido de incremento condicional si el ángulo es menor o igual a 14. Así llega a **15** y deja de crecer. |
| `0x08009B58` | Se escribe el objetivo en CCR4 de TIM2. Más adelante se habilita la interrupción CC4. |
| `0x08007FB4` | Desde el callback de output compare se salta a `motor_control_commutate_now`. |

Esto comprueba qué lógica incorpora ese binario. Para identificar el firmware de una placa concreta haría falta comparar su imagen de programa con la del ejecutable correspondiente. Para conocer el ángulo efectivo en marcha haría falta una medición temporal. Ninguna de esas dos comprobaciones se hizo sobre la placa al preparar esta guía.
