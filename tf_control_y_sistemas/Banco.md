# Desenganche con glicerina al 60 % en masa

La [curva de carga](../simulacion_agitador/curvas_experimentales/curva-glicerina60-40mm.csv) corresponde a una solución de agua y glicerina en taza de vidrio, con 40 mm de altura de líquido. El barrido termina a 2050 rpm.

## Estimaciones previas al nuevo ensayo del 14 de diciembre de 2026

| Método | Datos de glicerina utilizados | Velocidad extrapolada |
|---|---|---:|
| Modelo original calibrado con agua y azúcar | Propiedades tabuladas a 20 °C | 3058 rpm |
| Curva histórica del agua multiplicada por el factor experimental de 1,627 | Nueve consignas de 1300 a 2050 rpm a 40 mm | 2619 rpm |
| Recta propia hasta el umbral histórico de par | Los mismos nueve puntos | 2756 rpm |

Los tres cálculos usan el umbral histórico estimado con agua a 266 cm³. El [modelo original](informe/datos/predecir_desenganche.py) da un factor de 1,339 sin ajustar parámetros con los datos de glicerina. Las otras dos estimaciones sí usan su curva. Son hipótesis para comparar con una subida lenta y no límites de operación.

Los 20 °C son una referencia de cálculo. La temperatura del banco aún no está registrada. Se usaron las propiedades de la [mezcla al 60 % en masa, tabla 1](https://ilasseurope.org/ICLASS/iclass2012_Heidelberg/Contributions/Paper-pdfs/Contribution1140_b.pdf#page=3) y del [agua a 20 °C, tabla C-1](https://repository.unpas.ac.id/26685/1/Nuradito%20Muhardian%20Damastu.pdf#page=65).

## Registro del ensayo

El [segundo barrido de glicerina](../simulacion_agitador/curvas_experimentales/curva-glicerina-60-40mm-desenganche.csv) incluye 22 consignas. Al pasar de 2900 a 3000 rpm, el rotor pasó de 2899 a 3007 rpm, la corriente bajó de 160,8 a 106,4 mA y el duty de 59,06 a 55,52 %. A 3050 rpm la corriente siguió baja (110,5 mA).

Respecto del primer escalón con carga reducida (3000 rpm), las diferencias firmadas son +58 rpm para el modelo original, −381 rpm para el escalado y −244 rpm para la recta propia. El CSV no mide el giro de la cápsula.

Anotar la temperatura, la altura de líquido y la forma de subida. Si se usan escalones, registrar el incremento y la espera. Si se usa una rampa, registrar la pendiente en rpm/s. Observar la cápsula directamente y distinguir la consigna de las rpm medidas en el rotor.

| Repetición | Temperatura | Altura | Subida | Últimas rpm acoplada | Primeras rpm desacoplada |
|---|---|---|---|---:|---:|
| 1 | Sin registrar | 40 mm | 100 rpm por paso hasta 3000, luego 50 rpm | 2900 (inferido) | 3000 (inferido) |
| 2 | | | | | |
| 3 | | | | | |

## Agua a 40 mm en el mismo recipiente

En el [barrido de agua](../simulacion_agitador/curvas_experimentales/curva-agua-40mm-desenganche.csv) se observó directamente que la cápsula se soltó durante el paso de 3700 a 3800 rpm de consigna. Al aproximar el vaso de 77,5 mm de diámetro interior por un cilindro, 40 mm corresponden a 188,7 mL. El archivo contiene 32 escalones de 1000 a 4100 rpm. No registra la temperatura ni el tiempo de espera.

| Consigna (rpm) | Rotor (rpm) | Corriente de bus (mA) | Duty (%) | Potencia de bus (W) |
|---:|---:|---:|---:|---:|
| 3700 | 3700 | 155,6 | 69,24 | 1,905 |
| 3800 | 3810 | 118,2 | 67,04 | 1,449 |
| 4100 | 4101 | 125,9 | 71,86 | 1,543 |

La corriente bajó un 24,0 %. Las dos predicciones previas superaron el extremo superior del intervalo observado. La referencia fija de 3900 rpm lo superó en 100 rpm y la extrapolación de 4092 rpm en 292 rpm. No se reajustó el modelo.

### Comparación de las curvas antes de la caída

La [curva de 266 mL](../simulacion_agitador/curvas_experimentales/curva-agua-266-cm3-escalera.csv) usa pasos de 250 rpm hasta 3750. Al interpolarla linealmente por consigna, el barrido de 40 mm consumió en promedio 6,23 mA menos entre 1000 y 3700 rpm. Las 28 diferencias tuvieron el mismo signo, aunque la primera fue de solo 0,1 mA. A 3500 rpm, consigna común sin interpolar, se midieron 145,8 y 157,8 mA respectivamente. Los protocolos difieren y los puntos de una curva no son repeticiones independientes.

Los dos archivos de 300 mL terminan a 2050 rpm. A 2000 rpm, los valores de 189, 266 y 300 mL fueron 106,8, 113,3 y [115,5](../simulacion_agitador/curvas_experimentales/curva-agua-300.csv) o [115,1](../simulacion_agitador/curvas_experimentales/curva-agua-300cc.csv) mA. A igual altura de 40 mm y 2900 rpm, el agua consumió 131,3 mA y la mezcla de glicerina 160,8 mA.

### Qué se puede inferir del par

Con la ecuación del informe y la misma tara en aire, el par adicional estimado en el último punto antes de cada caída fue de 2,06 mN·m en agua y 2,32 mN·m en glicerina. No son medidas del par magnético máximo. La estimación depende de las pérdidas supuestas y no hay muestras durante la transición.

Como control de repetibilidad, entre el [primer barrido de agua a 40 mm](../simulacion_agitador/curvas_experimentales/curva-agua-40mm.csv) y el nuevo, la diferencia media firmada (nuevo menos anterior) en las 11 consignas comunes de 1000 a 2000 rpm fue de +0,05 mA, pero el duty bajó en promedio 0,56 puntos porcentuales. Con la misma ecuación esto desplaza el par estimado en −0,19 mN·m. No conviene atribuir toda la diferencia entre los dos últimos puntos al acople.
