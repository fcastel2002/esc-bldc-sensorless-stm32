"""Prediccion de la velocidad de desenganche (apartado 6.5 del informe).

Par del fluido a partir de las curvas de carga, T_f = (k/R)(d*Vbus - k*w - Va),
ajuste lineal entre 1250 y 2050 rpm y cruce con el T_max calibrado con azucar.
"""
import csv
from pathlib import Path
import numpy as np

K, R = 0.016, 5.7               # V.s/rad, ohm (secciones 3 y 5)
N_AZUCAR = 2800                 # rpm: desenganche observado, subida progresiva
CURVAS = Path(__file__).resolve().parents[3] / "simulacion_agitador" / "curvas_experimentales"


def tension(archivo):
    with open(CURVAS / archivo) as f:
        filas = list(csv.DictReader(f))
    n = np.array([float(x["rpm_mean"]) for x in filas])
    v = np.array([float(x["duty_pct"]) * float(x["bus_v"]) / 100 for x in filas])
    return n, v - K * n * np.pi / 30


n, y = tension("curva-aire.csv")
VA = y[n < 1600].mean()         # solo con la barra acoplada
print(f"V_a = {VA:.3f} V")

par, recta = {}, {}
for nombre, archivo in (("agua 266", "curva-agua-266-cm3-escalera.csv"),
                        ("agua 300", "curva-agua-300.csv"),
                        ("azucar", "curva-azucar3-40.csv")):
    n, y = tension(archivo)
    T = 1e3 * K / R * (y - VA)  # mN.m
    s = (n > 1240) & (n < 2060)
    par[nombre], recta[nombre] = (n, T), np.polyfit(n[s], T[s], 1)

T_max = np.polyval(recta["azucar"], N_AZUCAR)
print(f"T_max = {T_max:.2f} mN.m")
for nombre, (a, b) in recta.items():
    nd = (T_max - b) / a
    print(f"{nombre}: T = {a*1e3:.3f} n/1000 {b:+.3f}; n_dec = {nd:.0f}; 0,85 n_dec = {0.85*nd:.0f}")
    print("  ", " ".join(f"({x:.0f},{t:.2f})" for x, t in zip(*par[nombre])))
n, T = par["agua 266"]
print(f"agua a {n[-1]:.0f}: medido {T[-1]:.2f}, recta {np.polyval(recta['agua 266'], n[-1]):.2f}")
c = [(T[s]*n[s]**2).sum()/(n[s]**4).sum() for s in [(n > 1240) & (n < 2060)]][0]
print(f"  cuadratica {c*n[-1]**2:.2f}")
