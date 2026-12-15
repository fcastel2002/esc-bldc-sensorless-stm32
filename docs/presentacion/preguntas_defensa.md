# Preguntas para la defensa del agitador

## ¿Por qué un PI y no un PID?

> En el rango de frecuencias donde trabaja el lazo, la planta se aproxima bien por un primer orden. Con el proporcional ajusto la respuesta y con el integral puedo sostener el nuevo duty que exige una carga constante aunque el error ya haya vuelto a cero. La derivada podría aportar amortiguamiento, pero la velocidad llega a saltos. A 1000 rpm recibo un dato cada 15 ms y ejecuto el control cada 2 ms. Antes de agregar una derivada y su filtro tendría que demostrar qué mejora aportan.

**Si piden la cuenta**, para la planta nominal de ganancia \(K'=2{,}95\) rpm por cuenta y \(\tau=0{,}57\) s, al cerrar el lazo sin retardo queda

\[
\tau s^2+(1+K'K_p)s+K'K_i=0.
\]

Las dos ganancias permiten elegir la frecuencia natural y el amortiguamiento del modelo ideal. Después hay que verificar el cero del PI, el retardo y la saturación. El margen de fase calculado fue de 69° a 1000 rpm y 46° en el caso extremo a 400 rpm. El objetivo era al menos 45°.

**¿Cumplió en el banco?** En tres subidas de 1000 a 1250 rpm con agua a 800 rpm/s, los picos de 1265 a 1266 rpm dan un 6 a 6,4 % sobre el cambio de 250 rpm. La banda del 2 % equivale a ±5 rpm. El primer dato que se mantiene en banda aparece a 1,165, 1,040 y 0,965 s en las trazas alineadas. Con telemetría cada 0,1 s, conviene decir «alrededor de un segundo». No se puede asegurar que todas las corridas cumplieran el objetivo de un segundo. Ver [anexo, pág. 3](respaldo.pdf#page=3).

**¿Entonces podría servir un PID?** Sí, si una comparación con derivada filtrada sobre la medición reduce el sobrepaso o el tiempo de recuperación sin aumentar demasiado las variaciones del duty. No hay una comparación PI contra PID en estos ensayos. La rampa limita la pendiente de la consigna. El PI sigue corrigiendo cambios de carga durante esa rampa.

## ¿Qué pasa si aumenta mucho la viscosidad?

> Si aumenta el par resistente, el PI puede recuperar las rpm del rotor mientras tenga margen de actuación. La cápsula seguirá al imán mientras el acople pueda transmitir el par que requiere el movimiento. Un cambio de viscosidad por sí solo no implica desenganche.

En régimen estacionario, la demanda de la cápsula se debe al rozamiento y al fluido. Para acelerar hay que sumar \(J_{2,\mathrm{ef}}\dot\omega_2\). El motor puede recuperar la consigna aunque la cápsula pierda sincronismo porque el sensor mide el rotor.

## ¿Qué torque estamos viendo?

El [primer gráfico](respaldo.pdf#page=1) muestra el **par magnético transmitido a la cápsula** en Simulink. El modelo da \(T_c=T_{\max}\sin\delta\). El motor produce además el par necesario para acelerar su propio rotor y vencer sus pérdidas. El par adicional del líquido estimado en régimen corresponde a otra magnitud.

* A los 1,43 s la simulación alcanza 90° y el par llega al máximo. El incremento de par por grado de atraso cae a cero.
* A los 1,50 s termina la rampa de consigna. El rotor sigue acelerando.
* Al pasar 180° el par cambia de signo y tiende a frenar la cápsula. A los 1,68 s el rotor ya le ganó una vuelta respecto del desfase inicial. El banco confirmó la pérdida, pero no midió ese instante.

**¿Cruzar 90° basta para declarar desenganche?** A 1200 rpm/s con \(18J_2\) la simulación llegó a 97,5° y recuperó el acople. Por eso se eligió una vuelta relativa como criterio de pérdida. El desfase inicial era 19,8°, de modo que el criterio se cumple cerca de 379,8° acumulados.

**¿Se midió la inercia efectiva?** Los factores 20, 22 y 24 reprodujeron las tres clasificaciones en agua. Se eligió 22 como valor intermedio. En otro ensayo, el escalón, dio 674 ms frente a 600 ms en el banco. No hay evidencia de una inercia única transferible entre ensayos.

## Trabajo adicional sobre la pérdida de sincronismo

**Para contar en unos 30 segundos con la [última lámina](presentacion_agitador.pdf#page=8)**

> También probé si podía anticipar cuándo se suelta la cápsula. A 3500 rpm, con menos agua el motor consumía menos corriente. Sin embargo, la cápsula se soltó antes. Con 189 mL la vi soltarse entre 3700 y 3800 rpm. Con 266 mL había llegado a unas 3900. Los pasos de velocidad eran distintos, así que todavía no puedo separar el efecto del volumen del efecto de la aceleración. Me interesa medir si el líquido amortigua las oscilaciones de la cápsula después de cada cambio.

**¿Cómo se distinguen el arrastre y la amortiguación?** En régimen interesa cuánto par hace falta para sostener una velocidad. Durante un cambio de consigna interesa, además, si la cápsula oscila respecto del imán y cuánto tardan en disminuir esas oscilaciones. Una corriente media mayor no permite medir ese decaimiento. Una respuesta más lenta también podría deberse a una mayor inercia efectiva.

**¿Cómo probarías esa hipótesis?** Repetir el mismo escalón desde las mismas rpm, con la misma rampa, temperatura y geometría, variando solo la altura del agua. Mantener el acople durante la prueba. Registrar el ángulo de la cápsula y del imán en simultáneo y comparar cuánto se reducen los picos sucesivos de desfase respecto de su nuevo equilibrio. Si la cápsula salta físicamente, una cámara lateral permitiría distinguir ese movimiento vertical de las oscilaciones angulares. El modelo de dos inercias solo describe el giro.

**¿Por qué no se incluyó el predictor en el informe?** El escalado con densidad y viscosidad era una ley de potencias con un exponente ajustado con azúcar. Para glicerina estimó 3058 rpm y la corriente cayó entre 2900 y 3000 rpm. La referencia de 266 mL difería de los 189 mL del ensayo. Al extrapolar linealmente el efecto del volumen, la predicción se alejó más de los dos resultados a 40 mm. En agua pasó de 3900 a 4092 rpm y en glicerina de 3058 a 3202 rpm. Ese contraste figura en el [registro del banco](../../tf_control_y_sistemas/Banco.md) y en el [anexo](respaldo.pdf#page=5).

La [figura de los tres líquidos](respaldo.pdf#page=4) estima el par adicional con \(k(dV_\mathrm{bus}-k\omega-V_a)/R\), suponiendo que se mantienen las pérdidas en aire. La corriente medida es de bus. No se debe multiplicar directamente por la constante de par del motor.

## Antes de exponer

La lámina 3 indica un duty de 0,20 en RUNNING. El [valor por defecto](../../firmware/Core/Inc/hard_config.h#L34) es 0,45 y admite configuración. Si el banco usó 0,20, aclarar que es el ajuste del ensayo. Sin ese registro, alcanza con decir «duty fijo configurable al terminar el arranque».

### Datos y fundamentos

- [Informe, parámetros físicos y sintonía](../../tf_control_y_sistemas/informe/informe_defensa.pdf#page=9) y [guía de los eventos simulados](../../simulacion_agitador/guia_desenganche_rampas.md#L365).
- [Trazas del PI](../../tf_control_y_sistemas/informe/datos/lazo_banco.dat), [cálculo del par magnético](par_rampas.py) y [comparación de extrapolaciones](../../tf_control_y_sistemas/informe/datos/predecir_desenganche.py).
- [Universidad de Michigan, acciones del PID](https://ctms.engin.umich.edu/CTMS/index.php?example=Introduction&section=ControlPID) y [Control Guru, efecto del ruido sobre la derivada](https://controlguru.com/measurement-noise-degrades-derivative-action/).
