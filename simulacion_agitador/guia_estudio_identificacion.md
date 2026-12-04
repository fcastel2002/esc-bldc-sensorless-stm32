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

- Estimar la constante eléctrica $L/R$ con los valores del `.mlx` ($L = 1{,}63$ mH, $R = 2{,}16\ \Omega$).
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

### 6.3 Caída del L298N (medición pendiente, opcional)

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
| $L$ | 1,63 mH | `.mlx` |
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
