"""Prediccion de la velocidad de desenganche (apartado 6.5 del informe).

1. Par del liquido desde las curvas de carga: T_f = (k/R)(d*Vbus - k*w - Va).
2. Referencia: recta del agua (266 cm3) entre 1250 rpm y su desenganche, a 3900 rpm.
   El par en ese punto es T_max.
3. Otro liquido a igual velocidad: lambda = rho^(1-alfa) * mu^alfa (relativos al agua).
   alfa sale de comparar azucar y agua (300 cm3) entre 1250 y 2050 rpm.
4. El desenganche observado del azucar (2800 rpm) no se usa: valida la prediccion.
"""
import csv
from pathlib import Path
import numpy as np

K, R = 0.016, 5.7               # V.s/rad, ohm (secciones 3 y 5)
N_AGUA = 3900                   # rpm: desenganche observado con agua
N_AZUCAR = 2800                 # rpm: idem con azucar, subida progresiva (validacion)
# (densidad, viscosidad) relativas al agua a 20 C: NBS C457 y suplemento de la 440
# (azucar), Kestin 1981 (sal)
AZUCAR = (1.173, 5.7)           # 140 g en 220 g de agua (38,9 % en masa)
LIQUIDOS = {"agua": (1, 1), "azucar 20 %": (1.083, 1.94), "sal 20 %": (1.150, 1.555),
            "azucar 39 %": AZUCAR}
CURVAS = Path(__file__).resolve().parents[3] / "simulacion_agitador" / "curvas_experimentales"


def tension(archivo):
    with open(CURVAS / archivo) as f:
        filas = list(csv.DictReader(f))
    n = np.array([float(x["rpm_mean"]) for x in filas])
    v = np.array([float(x["duty_pct"]) * float(x["bus_v"]) / 100 for x in filas])
    return n, v - K * n * np.pi / 30


n, y = tension("curva-aire.csv")
VA = y[n < 1600].mean()         # solo con la barra acoplada


def par(archivo):
    n, y = tension(archivo)
    return n, 1e3 * K / R * (y - VA)      # mN.m


n_w, T_w = par("curva-agua-300.csv")
n_s, T_s = par("curva-azucar3-40.csv")
s = (n_s > 1240) & (n_s < 2060)
ref = np.interp(n_s[s], n_w, T_w)
lam = (T_s[s] * ref).sum() / (ref**2).sum()
alfa = np.log(lam / AZUCAR[0]) / np.log(AZUCAR[1] / AZUCAR[0])

n, T = par("curva-agua-266-cm3-escalera.csv")
a, b = np.polyfit(n[n > 1240], T[n > 1240], 1)
T_max = a * N_AGUA + b
print(f"V_a = {VA:.3f} V; recta del agua: {a*1e3:.3f} n/1000 {b:+.3f} mN.m")
print(f"lambda azucar = {lam:.3f}; alfa = {alfa:.3f}; T_max = {T_max:.2f} mN.m")
for nombre, (rho, mu) in LIQUIDOS.items():
    l = rho**(1 - alfa) * mu**alfa
    nd = (T_max / l - b) / a
    print(f"  {nombre}: lambda = {l:.2f}; n_dec = {nd:.0f}; 0,85 n_dec = {0.85*nd:.0f}")
print(f"error con azucar 39 %: {((T_max / lam - b) / a / N_AZUCAR - 1) * 100:.0f} %")
