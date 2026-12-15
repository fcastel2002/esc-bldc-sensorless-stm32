# Volumen y desenganche en subida lenta

## Demostración en el aula

Abrí [ensayo_volumen.slx](ensayo_volumen.slx) y pulsá **Run**. El modelo tiene tres entradas amarillas y dos estimaciones en rpm. La superior incorpora el volumen. La inferior conserva el cálculo original para poder compararlos. El segundo de simulación solo permite evaluar las ecuaciones. No representa la duración de una subida.

1. Dejá las dos propiedades en 1 para agua. A 70 mm se obtienen 330 mL, unas 3741 rpm con el ajuste de volumen y 3900 rpm con el original.
2. Cambiá la altura a 40 mm, mantené el agua y repetí. El cálculo original sigue dando 3900 rpm. El nuevo da 4092 rpm por extrapolación. En el [ensayo posterior](../tf_control_y_sistemas/Banco.md) la cápsula se soltó en el paso de 3700 a 3800 rpm. La extrapolación empeoró la predicción.
3. Dejá la altura en 40 mm. En densidad escribí 1153.8/998.2 y en viscosidad 10.8/1.002 para la glicerina al 60 % en masa. El ajuste da 3202 rpm y el original 3058 rpm. La corriente del banco cayó entre 2900 y 3000 rpm. Incluir el volumen de esta forma empeora la estimación en este caso.

Para generar [el gráfico comparativo](volumen_desenganche.png), desde esta carpeta ejecutá en MATLAB:

~~~matlab
resultados = demo_volumen(true);
~~~

El script corre doce casos y comprueba los puntos de calibración. Las propiedades son relativas al agua a 20 °C, temperatura de referencia. Para el azúcar al 39 % en masa se usan 1,173 y 5,7. Se pueden variar por separado para estudiar sensibilidad, aunque una combinación arbitraria puede no corresponder a un líquido real.

## Qué hipótesis se pone a prueba

El [informe anterior](../tf_control_y_sistemas/informe/informe.tex#L1227) registra 3900 rpm para 266 mL de agua y 3600 rpm para 387 mL. Con el mismo vaso de diámetro interior 77,5 mm se aproxima el volumen como \(V=\pi(77{,}5)^2 h/4000\) en mL para \(h\) en mm. Se desprecia el volumen desplazado por la barra y cualquier variación de diámetro. Usá la altura en reposo.

Primero se interpola linealmente el umbral del agua. Después se supone que la pendiente de la recta de par en función de la velocidad cambia con el volumen manteniendo fijo su cruce con el eje de velocidad \(n_0=-b/a=574{,}6\) rpm. Se conserva el mismo factor de líquido \(\lambda\) que en el [predictor original](../tf_control_y_sistemas/informe/datos/predecir_desenganche.py).

\[
n_a(V)=3900-\frac{300}{121}(V-266),\qquad
\lambda=(\rho/\rho_a)^{1-\alpha}(\mu/\mu_a)^\alpha,\qquad
n_{\rm dec}=n_0+\frac{n_a(V)-n_0}{\lambda},\quad \alpha=0{,}065803.
\]

El original fija \(n_a=3900\). A igual densidad, duplicar la viscosidad multiplica la carga estimada por \(2^\alpha\simeq1{,}047\). Ese exponente se ajustó con azúcar. No demuestra que la viscosidad importe poco para cualquier mezcla.

Dos puntos de agua determinan una recta, pero no demuestran su forma ni que el efecto del volumen sea el mismo con glicerina. Este modelo calcula umbrales empíricos. Para estudiar aceleración, desfase y pérdida de una vuelta, usá [el modelo dinámico de rampas](ensayo_rampas.slx). No se modificaron sus parámetros.

## Prueba de banco con agua

**Primera prueba a 70 mm.** Es un punto intermedio que no se usó en el ajuste. Mantener vaso, barra, centrado, separación magnética, temperatura y protocolo de subida. Usar escalones de 50 rpm cerca del evento y esperar a que se estabilice el flujo. Registrar último escalón acoplado y primero desacoplado mirando la barra, además del CSV. Repetir si es posible. Comparar el intervalo con 3741 y 3900 rpm sin cambiar el ajuste.

**Prueba realizada a 40 mm.** Ver la [comparación de corrientes](../docs/presentacion/respaldo.pdf#page=6). Con 189 mL se registró menor consumo que con 266 mL, pero la pérdida ocurrió antes del umbral histórico de 3900 rpm. La diferencia de protocolo entre barridos impide aislar el efecto del volumen. Se conserva la recta original para mostrar el fallo de extrapolación.

| Agua | Altura | Intervalo observado | Temperatura | Paso y espera |
|---|---:|---|---|---|
| Interpolación | 70 mm | | | |
| Extrapolación | 40 mm | 3700 a 3800 rpm, observación visual | Sin registrar | Paso de 100 rpm, espera sin registrar |
