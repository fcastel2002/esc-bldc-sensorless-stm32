# Guía de estudio — Identificación de la planta del agitador

Objetivo: **comprender** de dónde sale cada número de la identificación, con papel y lápiz.
No se trata de llegar a un resultado, sino de poder explicar cada paso sin mirar nada.
Cada punto tiene preguntas guía; la idea es contestarlas razonando, y recién después
comparar con los datos medidos (tabla al final).

---

## 1. Del motor a la función de transferencia

### 1.1 Las dos ecuaciones del motor

Plantear el modelo eléctrico y el mecánico:

$$
L\,\frac{di}{dt} = v - R\,i - k_e\,\omega
\qquad\qquad
J\,\dot\omega = k_t\,i - B\,\omega
$$

Preguntas guía:
- ¿Qué representa cada término? ¿Cuál es una caída, cuál una fuente, cuál un almacenamiento de energía?
- En six-step conducen dos fases en serie. ¿Qué son entonces $R$, $L$ y $k_e$ en estas ecuaciones: valores por fase o línea a línea? ¿Por qué en el `.mlx` aparece `2*R` y `2*k_e`?
- ¿Por qué $k_t$ y $k_e$ son numéricamente iguales en unidades SI? (pista: balance de potencia, $k_t\,i\,\omega = k_e\,\omega\,i$).
- ¿Qué es $v$ en el banco? Relacionarlo con el duty $d$ y $V_{bus}$.

### 1.2 Llevarlo a Laplace

- Transformar ambas ecuaciones (condiciones iniciales nulas) y despejar $\Omega(s)/V(s)$.
- ¿De qué orden queda? ¿Cuántos polos tiene?
- Dibujar el diagrama de bloques: ¿dónde aparece la realimentación "interna" de la BEMF?

### 1.3 Polo dominante

- Estimar la constante eléctrica $L/R$ con los valores medidos ($L \approx 1{,}4$ mH, sección 6.3; $R = 2{,}16\ \Omega$).
- Compararla con $\tau \approx 0{,}7$ s medido. ¿Cuántas veces más rápido es el polo eléctrico?
- ¿Por qué, si un polo es mucho más rápido que el otro, se puede despreciar? ¿Qué se supone que "ya terminó" cuando lo despreciamos? (pista: poner $L \to 0$ en la ecuación eléctrica y ver qué queda).
- Este es el concepto de **polo dominante**: ¿en qué situación dejaría de valer?

### 1.4 Los parámetros del primer orden

Con $L \to 0$, deducir **vos mismo**:

$$
K = \frac{k_t\,V_{bus}}{R\,B_{tot}}, \qquad \tau = \frac{J}{B_{tot}}, \qquad B_{tot} = B + \frac{k_t\,k_e}{R}
$$

Preguntas guía:
- ¿Por qué aparece $V_{bus}$ en $K$ si la entrada es el duty?
- **Amortiguamiento eléctrico** $k_t k_e/R$: ¿por qué la BEMF se comporta como un roce viscoso? Explicarlo con palabras: si el motor acelera, ¿qué pasa con la corriente y con el torque?
- ¿Qué pasaría con $\tau$ si $R$ fuera más chica? ¿Y si el motor estuviera en vacío absoluto ($B = 0$)?
- A partir de $K$ y $\tau$ medidos, ¿cómo se despeja $J$? ¿Qué parámetros hay que conocer de antemano y por qué $J$ es sensible a $R$?
- ¿Por qué un error en $R$ **no** cambia la respuesta de velocidad simulada si $J$ y $B$ se calcularon con esa misma $R$? (pista: dividir toda la ecuación mecánica por un factor $\alpha$).

---

## 2. Primer orden y lectura de un escalón

### 2.1 La respuesta temporal

- Resolver $\tau\,\dot y + y = K\,u$ para un escalón de amplitud $\Delta u$.
- ¿Por qué en $t = \tau$ la respuesta llega al 63 %? ¿De dónde sale ese número?
- ¿A qué porcentaje llega en $2\tau$, $3\tau$, $5\tau$? ¿Por qué se dice que "a 3τ ya está"?
- ¿Cuál es la pendiente de la respuesta en $t = 0^+$? ¿Qué relación tiene con $\tau$? (otra forma de medir $\tau$ con una regla).

### 2.2 Leer K y τ a mano

- Tomar uno de los CSV de `curvas_experimentales/` y graficarlo (o imprimirlo).
- Leer a mano: valor inicial, valor final, $\Delta\omega$, $\Delta d$ → $K$.
- Marcar el 63 % de $\Delta\omega$ y leer $\tau_{63}$.
- Comparar con el ajuste de la GUI (`/escalon`). ¿Por qué pueden diferir un poco? ¿Qué método usa cada uno (un punto vs. todos los puntos)?

### 2.3 Tiempo muerto

- ¿Qué es un tiempo muerto y cómo se ve en la respuesta al escalón?
- ¿Por qué el del banco no se pudo medir? Relacionarlo con el período de muestreo del ensayo (16 ms con divisor 8).
- ¿Qué parte del retardo es de la planta y qué parte es del sensor de velocidad?

### 2.4 El divisor de muestreo

- El ensayo guarda 256 muestras. ¿Cómo se relacionan el divisor, el período de muestreo y la duración de la ventana?
- ¿Por qué la ventana tiene que durar varias $\tau$? ¿Qué pasa con el ajuste si se corta antes de llegar al régimen?

---

## 3. Linealización y punto de operación

### 3.1 Por qué K y τ casi no cambian con la velocidad

- Revisar la tabla de resultados con carga (al final). $K$ varía ±5 % y $\tau$ ±8 % entre 1000 y 2400 rpm.
- ¿Qué parámetro físico tendría que cambiar con la velocidad para que $K$ o $\tau$ cambien mucho? (pista: el roce del agua, $B$).
- ¿Qué significaría para el control que cambiaran mucho? (no hace falta resolverlo, solo entender la consecuencia).

### 3.2 Pequeña señal

- ¿Qué es un punto de operación? Identificar en el `.mlx` las variables `d_0`, `I_0`, `w_0`.
- ¿Por qué una caída **constante** (el ~1,3 V del L298N) no afecta $K$ ni $\tau$? (pista: derivar o restar dos puntos cercanos; ¿qué pasa con una constante?).
- ¿Qué es entonces lo que sí importa del puente para el modelo de pequeña señal? (resistencia incremental).

---

## 4. Lo que el modelo lineal no explica

### 4.1 Asimetría subida / bajada

Datos: en vacío $\tau_{subida} = 885$ ms y $\tau_{bajada} = 1595$ ms; con carga 710 ms y 930 ms.

- Dibujar una rama del L298N (transistores bipolares + diodos externos) con el motor.
- Seguir el camino de la corriente cuando el duty **sube**.
- Seguir el camino cuando el duty **baja**: ¿puede el puente invertir la corriente? ¿Por dónde circula? ¿Qué frena al motor?
- ¿Por qué la asimetría es menor con agua?
- ¿Qué no linealidad habría que agregar en Simulink para reproducirlo? (pensar en qué signo de corriente está permitido).

### 4.2 Dos inercias

- Revisar el modelo de dos inercias del `.mlx`: rotor + imán impulsor ($J_1$) acoplado magnéticamente a la píldora ($J_2$).
- Calcular $J_2$ con la geometría: $J = m\left(\frac{L^2}{12} + \frac{r^2}{4}\right)$, con $L = 23$ mm, $d = 7{,}7$ mm, $m \approx 3{,}5$ g.
- Compararla con $J_1$. ¿Por qué un ensayo de primer orden no puede distinguirla?
- ¿Qué parte de la carga sí se "ve" en el escalón? (pista: comparar $K$ y $\tau$ vacío vs. carga).
- ¿Por qué el $J$ calculado con carga dio 6–17 % menor que en vacío, si físicamente no puede bajar? (pista: el agua tiene su propia dinámica).

### 4.3 El acople magnético

- ¿Qué pasa cuando la píldora se desacopla (por ejemplo a alta velocidad)? ¿Cómo se ve en la corriente y en las curvas de carga?
- El vórtice aparece a alta velocidad pero no cambió el ensayo: ¿por qué podría ser? (pensar en qué tan grande es el cambio de $B$ frente a $B_{tot}$).

---

## 5. Muestreo y sensor

- El lazo de control corre cada 2 ms; la velocidad se actualiza cada ~28 ms. ¿Por qué el sensor es más lento? (pista: cómo se mide la velocidad a partir de los cruces por cero).
- ¿De qué depende ese período? ¿Cambia con la velocidad?
- Un retardo dentro de un lazo cerrado: ¿qué efecto tiene en la fase? Representarlo en Laplace ($e^{-sT}$) y pensar qué le hace a un diagrama de Bode.
- ¿Conviene modelar ese retardo como parte de la planta o del sensor en Simulink? ¿Por qué?

---

## 6. Mediciones eléctricas

### 6.1 Resistencia

- ¿Por qué todo óhmetro mide en realidad $V/I$? ¿Qué diferencia hay entre medir a 2 hilos y a 4 hilos (Kelvin)?
- ¿Por qué hay que restar la lectura con las puntas en corto?
- Con tres mediciones línea a línea en estrella, plantear el sistema y despejar $R_U$, $R_V$, $R_W$.
- Si el exceso aparece en los dos pares que comparten un borne, ¿qué se concluye?
- ¿Por qué para el modelo alcanza el promedio $R_{LL}$? (cuántos sectores conduce cada par).
- ¿Qué es la $R$ del lazo y por qué es mayor que la del motor? ¿Cómo se estima comparando dos cargas a la misma velocidad?

$$
R_{lazo} = \frac{\Delta(d\,V_{bus})}{\Delta i}
$$

  ¿Por qué se cancelan $k_e\,\omega$ y la caída fija?

### 6.2 Constante de BEMF

- ¿Cómo se obtiene $k_e$ de la curva de carga en aire ($d\,V_{bus}$ vs. $\omega$)? ¿Qué es la pendiente y qué es la ordenada al origen?
- ¿Por qué $V_{bus}/K$ es una **cota** de $k_e$ y no su valor exacto?

### 6.3 Inductancia (medida el 06/12)

**Qué se puede medir.** Con el motor en estrella y sin acceso al neutro, cualquier
instrumento ve dos fases en serie: se mide la inductancia de línea $L_{LL}$. Si por el
par U–V circula $i$ ($i_U = i$, $i_V = -i$, $i_W = 0$):

$$
\lambda_U = L_s i_U + M i_V = (L_s - M)\,i
\quad\Rightarrow\quad
v_{UV} = 2R\,i + 2(L_s - M)\frac{di}{dt}
\quad\Rightarrow\quad
L_{LL} = 2(L_s - M)
$$

Con tres bornes no se separan la autoinductancia $L_s$ y la mutua $M$, pero no hace
falta: en six-step siempre conducen dos fases con corrientes opuestas, que es justo esta
situación. El valor por fase es $L = L_{LL}/2$, igual que $R = R_{LL}/2$.

**Cuánto importa.** $\tau_e = L/R \approx 0{,}65$ ms contra $\tau \approx 0{,}7$ s del
escalón de velocidad. En la linealización del `.mlx`, llevar $L$ de 0,8 a 3,2 mH cambia
la $\tau$ del escalón en 0,2 ms sobre 726 ms y no cambia $K$. Para el modelo de velocidad
alcanza con ±30 %, y por la misma razón $L$ no se puede identificar con los escalones de
velocidad.

**Ensayo.** Rotor detenido (sin FCEM). Una fuente de continua se conecta a mano a un borne
del motor; en serie, del lado de masa, va un shunt $R_{sh} = 0{,}95 \pm 0{,}1\ \Omega$
(1,2–1,3 Ω leídos menos 0,3 Ω de puntas). Osciloscopio en disparo único:

- CH1 sobre el shunt: $i = v_{sh}/R_{sh}$. El shunt hace falta porque el osciloscopio sólo
  mide tensiones y $L$ sólo aparece en la evolución de la corriente.
- CH2 en el borne positivo de la fuente: $v_2$, la tensión realmente aplicada al lazo
  (cable, contacto, motor y shunt).
- Masas de las dos puntas en el negativo de la fuente.

Capturas: `curvas_experimentales/inductancia-20261206-DEFAULT2/3/4.csv` (CH1) y
`...-DEFAULT5-CH2.csv` (CH2 de la misma adquisición que DEFAULT4). DEFAULT2 se adquirió a
500 mV/div; DEFAULT3 y DEFAULT4, a 200 mV/div.

**Por qué no alcanzó con leer τ.** El primer intento fue medir $\tau$ al 63 % y hacer
$L_{LL} = \tau\,R_{total}$. Falló por la fuente:

1. $R_{total}$ no es $R_{LL}$: incluye el shunt, el cable, el contacto y la resistencia
   interna de la fuente, que cayó de 6,3 V en vacío a ~4,6 V con 0,85 A.
2. La caída de la fuente **no es proporcional a la corriente**. Equivale a ~0,8 Ω a los
   0,25 ms y a ~2,1 Ω a los 1,1 ms: sigue creciendo cuando la corriente ya casi no cambia.
   La tensión aplicada no es un escalón y la corriente no es una sola exponencial. En
   DEFAULT4 la corriente se pasa y después baja, porque la fuente queda por debajo de
   $R\,i$ (ahí $L\,di/dt < 0$).
3. Consecuencia: $\tau$ dependía de la ventana de ajuste (DEFAULT4: 240–305 µs; DEFAULT3:
   400–500 µs). Las capturas tienen la misma pendiente inicial y la misma corriente final,
   pero distinta forma. En un RL de primer orden eso es imposible (igual $I_\infty = E/R$
   implica igual $R$ y entonces igual $\tau = L/R$): el lazo cambió durante el transitorio.

**La regresión.** Midiendo a la vez la tensión aplicada y la corriente, la ecuación del
lazo vale en cada instante, haga lo que haga la fuente:

$$
v_2 = R\,i + L_{LL}\frac{di}{dt}
\qquad\Rightarrow\qquad
L_{LL}(t) = \frac{v_2 - R\,i}{di/dt}
$$

- $R$ sale del régimen, donde $di/dt \approx 0$: $R = v_2/i \approx 5{,}7\ \Omega$. Es
  $R_{LL} + R_{sh} = 5{,}28\ \Omega$ más ~0,4 Ω de cable y contacto, así que cierra.
- $di/dt$ sale de la corriente suavizada (Savitzky–Golay, ventana de 60 µs), para no
  derivar el ruido del ADC.

| $i$ | $L_{LL}$ | Efecto de $R \pm 0{,}2\ \Omega$ |
|---|---|---|
| 0,1–0,25 A | 2,50–2,55 mH | < 1 % |
| 0,5 A | ~2,0 mH | ± 5 % |
| 0,8 A | ~1,7 mH | ± 15 % |

Una regresión con una sola $L$ sobre toda la curva da 2,2–2,35 mH según la ventana: es un
promedio de una $L$ que no es constante. Como control, la pendiente inicial
($L_{LL} = E\,R_{sh}/(dv_{sh}/dt)_0$, válida porque en $t = 0^+$ no circula corriente y
ninguna resistencia tiene caída) dio 2,65–2,7 mH en la misma captura, un 5 % arriba.

**Por qué se toma la $L$ de corriente baja.**

1. Es la del punto de operación. Con los parámetros del `.mlx`, la corriente de fase es
   $I_0 \approx 0{,}08$ A a 1000 rpm y ~0,16 A a 2400 rpm, con carga: dentro de la meseta
   de 0,1–0,25 A. El modelo se linealiza ahí.
2. Es la medición más robusta: a corriente baja $R\,i \ll v_2$, así que el resultado casi
   no depende de $R$ (< 1 % con ±0,2 Ω). A 0,8 A esa misma incertidumbre da ±15 %.
3. No la afecta el fenómeno que hace bajar $L$, que aparece recién a corriente alta.

**Por qué $L$ baja con la corriente: sin confirmar.** Dos hipótesis:

- Saturación del hierro: después del primer toque el rotor queda alineado con el campo del
  par, y la corriente suma flujo al del imán.
- El rotor empieza a girar y su FCEM le quita tensión a la inductancia. Con el imán
  impulsor montado ($J_1 = 5{,}1\cdot10^{-5}$ kg·m²) la FCEM a 1 ms es de ~5 mV,
  despreciable; con el motor suelto ($J \sim 10^{-6}$) serían ~0,2 V, suficiente.

Ensayo para separarlas: trabar el rotor y repetir. Si $L$ sigue bajando, es saturación.

**Resultado.**

| Captura | $L_{LL}$ a corriente baja | Método |
|---|---|---|
| DEFAULT4 + DEFAULT5 | 2,55 mH | Regresión con $v_2$ medida |
| DEFAULT3 | 3,0–3,2 mH | Pendiente inicial, con $E = 6{,}2$ V supuesta (sin CH2) |

$$
L = \frac{L_{LL}}{2} \approx 1{,}4\ \text{mH} \pm 15\ \%
$$

El ±15 % junta la diferencia entre capturas (~10 %) y la incertidumbre de $R_{sh}$
(~10 %, que escala $i$ y por lo tanto $L$). No se registró qué par ni en qué posición
estaba el rotor en cada captura; la diferencia entre DEFAULT3 y DEFAULT4 puede venir de ahí
(hipótesis). El 1,63 mH que tenía el `.mlx` queda 15 % arriba: no cambia la respuesta de
velocidad.

Para repetirlo mejor: anotar par y posición del rotor; medir siempre la tensión aplicada
(CH2) o usar una fuente dura; fijar los V/div antes de disparar, porque el `.bsv` guarda los
códigos del ADC con la escala de adquisición (`--vdiv` de `bsv_a_csv.py` es esa escala).

Preguntas guía:
- ¿Por qué la pendiente en $t = 0^+$ no depende de ninguna resistencia, ni siquiera de la
  de la fuente?
- Con un escalón ideal y un RL, ¿por qué dos capturas con la misma corriente final tienen
  que tener la misma $\tau$?
- ¿Por qué a corriente alta la $L$ calculada es tan sensible a $R$? (mirar el numerador
  $v_2 - R\,i$).
- ¿Qué haría falta para medir $L_s$ y $M$ por separado?

### 6.4 Caída del L298N (medición pendiente, opcional)

- La caída propia del L298N: ¿cómo se separa de la resistencia del motor? ¿Para qué serviría (corriente simulada vs. INA219)?

---

## Datos de referencia

### Escalones (+5 % salvo indicación)

| Ensayo | $\tau$ | $K$ [rpm/unidad de duty] |
|---|---|---|
| Vacío, 1000 rpm (×2) | 885 ms | 7500 |
| Vacío, +10 %, 1000 rpm | 795 ms | — |
| Vacío, 1500 rpm | 950 ms | 7570 |
| Vacío, −5 %, 1000 rpm | 1595 ms | — |
| Carga, 1000 rpm | 710 ms | 6390 |
| Carga, −5 %, 1000 rpm | 930 ms | 6290 |
| Carga, 1500 rpm | 730 ms | 7010 |
| Carga, 1700 rpm | 710 ms | 6600 |
| Carga, 2400 rpm | 630 ms | 6300 |

Carga: 266 cm³ de agua a ~20 °C, taza cilíndrica Ø 77,5 mm × 56,4 mm, píldora 23 × 7,7 mm.

### Parámetros

| Parámetro | Valor | Origen |
|---|---|---|
| $V_{bus}$ | 12,3 V | INA219 |
| $R_{fase}$ | 2,16 Ω | Multímetro: UV 4,35 / UW 4,45 / VW 4,175 Ω, puntas restadas |
| $L$ | ≈ 1,4 mH ± 15 % ($L_{LL}$ 2,55–3,1 mH a corriente baja) | Escalón RL con osciloscopio y regresión con la tensión aplicada, 06/12 (sección 6.3). En el `.mlx` desde el 08/12 |
| $k_{e,LL}$ | ≈ 0,016 V·s/rad | Curva de carga en aire |
| $J_1$ | ≈ 5,2·10⁻⁵ kg·m² | Escalón en vacío |
| $J_2$ | ≈ 1,7·10⁻⁷ kg·m² | Geometría de la píldora |
| Caída fija del puente | ≈ 1,3 V | Ordenada al origen, curva en aire |
| $R_{lazo}$ | ≈ 4,5–6 Ω (estimación gruesa) | Curvas escalera aire vs. carga, 26/11 |

---

## Autoevaluación final

Si podés explicar esta cadena sin mirar nada, entendiste la identificación:

> circuito del motor → ecuaciones → $G(s)$ de segundo orden → polo dominante → primer orden →
> lectura de $K$ y $\tau$ del escalón → despeje de $B_{tot}$ y $J$ → qué no explica el modelo y por qué.
