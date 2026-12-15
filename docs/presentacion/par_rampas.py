"""Calcula el par magnético simulado a partir del desfase exportado por Simulink."""
import csv
import math
from pathlib import Path

BASE = Path(__file__).resolve().parent
RAMPAS = BASE.parents[1] / "tf_control_y_sistemas/informe/datos/rampas.dat"
T_MAX = 2.30  # mN m, valor del modelo dinámico

with RAMPAS.open() as datos, (BASE / "datos/par_rampas.dat").open("w") as salida:
    print("t_s T400 T800 T1200", file=salida)
    for fila in csv.DictReader(datos, delimiter=" "):
        t = float(fila["t_s"])
        pares = []
        for rampa in (400, 800, 1200):
            delta = float(fila[f"d{rampa}"])
            # El muestreo de 10 ms no resuelve bien las oscilaciones tardías.
            if rampa == 1200 and t > 1.70:
                delta = math.nan
            pares.append(f"{T_MAX * math.sin(math.radians(delta)):.5f}")
        print(fila["t_s"], *pares, file=salida)
