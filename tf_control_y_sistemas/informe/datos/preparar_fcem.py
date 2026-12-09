"""Genera fcem.dat (figura de la FCEM de linea) a partir de la captura del 06/12.

Toma la captura de memoria completa del osciloscopio (64000 muestras a 400 kS/s,
500 mV/div) y la reduce a 1600 puntos promediando bloques de 40 muestras.
Uso, desde la raiz del repositorio:
  python tf_control_y_sistemas/informe/datos/preparar_fcem.py
"""
import csv
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[3]
ORIGEN = RAIZ / 'simulacion_agitador/curvas_experimentales/fcem-20261206-DEFAULT1.csv'
DESTINO = Path(__file__).with_name('fcem.dat')
BLOQUE = 40

filas = list(csv.DictReader(ORIGEN.open()))
with DESTINO.open('w') as f:
    f.write('t_ms v\n')
    for i in range(0, len(filas) - BLOQUE + 1, BLOQUE):
        bloque = filas[i:i + BLOQUE]
        t = sum(float(r['t_s']) for r in bloque) / BLOQUE * 1e3
        v = sum(float(r['v']) for r in bloque) / BLOQUE
        f.write(f'{t:.3f} {v:.4f}\n')
print(f'{DESTINO} ({len(filas) // BLOQUE} puntos)')
