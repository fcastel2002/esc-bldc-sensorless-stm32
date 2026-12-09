"""Ajusta los escalones del 07/12 y genera escalones.dat (figura de la seccion 5).

Modelo: n(t) = n0 + dn (1 - exp(-(t - theta)/tau)) para t > theta, con n0 el
promedio previo al escalon. K = dn / (d1 - d0), en rpm por unidad de duty.
escalones.dat lleva la medicion de los escalones de +5 % a 1000 rpm, en aire y
con agua, y la curva ajustada de cada uno.
Uso, desde la raiz del repositorio:
  python tf_control_y_sistemas/informe/datos/preparar_escalones.py
"""
import csv
from pathlib import Path

import numpy as np
from scipy.optimize import curve_fit

RAIZ = Path(__file__).resolve().parents[3]
CARPETA = RAIZ / 'simulacion_agitador/curvas_experimentales'
DESTINO = Path(__file__).with_name('escalones.dat')
FIGURA = {'aire': 'escalon-20261207-221812-aire.csv',
          'agua': 'escalon-20261207-222302-carga.csv'}


def leer(nombre):
    filas = list(csv.DictReader((CARPETA / nombre).open()))
    t = np.array([float(r['time_ms']) for r in filas]) / 1e3
    n = np.array([float(r['rpm']) for r in filas])
    d = np.array([float(r['duty_percent']) for r in filas]) / 100
    return t, n, d


def ajustar(nombre):
    t, n, d = leer(nombre)
    n0 = n[t < 0].mean()
    m = t >= 0

    def modelo(tt, dn, tau, theta):
        return n0 + dn * (1 - np.exp(-np.clip(tt - theta, 0, None) / tau))

    p, _ = curve_fit(modelo, t[m], n[m], p0=[n[-20:].mean() - n0, 0.7, 0.02],
                     bounds=([-5000, 0.01, 0], [5000, 20, 0.5]))
    rms = (n[m] - modelo(t[m], *p)).std()
    return t, n, d, n0, p, modelo(t, *p), rms


for nombre in sorted(CARPETA.glob('escalon-20261207-*.csv')):
    _, _, d, n0, (dn, tau, theta), _, rms = ajustar(nombre.name)
    K = dn / (d[-1] - d[0])
    print(f'{nombre.name:36s} n0={n0:5.0f} dd={100 * (d[-1] - d[0]):+5.2f} % '
          f'K={K:5.0f} tau={tau * 1e3:4.0f} ms theta={theta * 1e3:3.0f} ms '
          f'rms={rms:.1f} rpm')

columnas = {}
for clave, nombre in FIGURA.items():
    t, n, _, _, _, ajuste, _ = ajustar(nombre)
    columnas['t_s'] = t
    columnas[clave] = n
    columnas[clave + '_ajuste'] = ajuste
with DESTINO.open('w') as f:
    f.write(' '.join(columnas) + '\n')
    for fila in zip(*columnas.values()):
        f.write(' '.join(f'{x:.3f}' for x in fila) + '\n')
print(DESTINO)
