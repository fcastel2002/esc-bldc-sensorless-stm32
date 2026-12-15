"""Extrapolación exploratoria de desenganche. No fija límites de operación.

1. Par del liquido desde las curvas de carga: T_f = (k/R)(d*Vbus - k*w - Va).
2. Referencia: recta del agua (266 cm3) entre 1250 rpm y su desenganche, a 3900 rpm.
   El par en ese punto es T_max.
3. Otro liquido a igual velocidad: lambda = rho^(1-alfa) * mu^alfa (relativos al agua).
   alfa sale de comparar azucar y agua (300 cm3) entre 1250 y 2050 rpm.
4. Se reserva el evento del azúcar, pero el ajuste ya usa su curva de carga.
5. Las series de 40 mm se comparan por consigna. No mezclar sus condiciones
   con las históricas. Con --exportar se genera la tabla para las figuras.
"""
import argparse
import csv
from pathlib import Path
import numpy as np

K, R = 0.016, 5.7               # V.s/rad, ohm (secciones 3 y 5)
N_AGUA = 3900                   # rpm: desenganche observado con agua
N_AZUCAR = 2800                 # rpm: idem con azucar, subida progresiva (validacion)
# (densidad, viscosidad) relativas al agua a 20 C: NBS C457 y suplemento de la 440
# (azucar)
AZUCAR = (1.173, 5.7)           # 140 g en 220 g de agua (38,9 % en masa)
# 60 % en masa a 20 °C como referencia. Propiedades en kg/m³ y mPa s.
# https://ilasseurope.org/ICLASS/iclass2012_Heidelberg/Contributions/Paper-pdfs/Contribution1140_b.pdf#page=3
GLICERINA_60 = (1153.8 / 998.2, 10.8 / 1.002)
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
nd = (T_max / lam - b) / a
print(f"Azúcar 39 %: {nd:.0f} vs. {N_AZUCAR} rpm, error {100*(nd/N_AZUCAR-1):+.1f} %")

# Predicción previa al ensayo. No interviene la curva de carga de glicerina.
rho_rel, mu_rel = GLICERINA_60
lam_g = rho_rel ** (1 - alfa) * mu_rel ** alfa
nd_g = (T_max / lam_g - b) / a
print(f"Glicerina 60 % m/m, referencia a 20 °C: lambda = {lam_g:.3f}, "
      f"modelo original = {nd_g:.0f} rpm")


def curva_40mm(nombre):
    archivo = f"curva-{nombre}-40mm.csv"
    n, t = par(archivo)
    with open(CURVAS / archivo) as f:
        filas = list(csv.DictReader(f))
    r = np.array([int(x["reference_rpm"]) for x in filas])
    if not np.all(np.diff(r) > 0) or np.max(abs(n-r)) > 3:
        raise ValueError(f"Revisar orden y seguimiento de las consignas en {archivo}")
    return r, n, t, [float(x["bus_ma"]) for x in filas]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exportar", action="store_true")
    args = parser.parse_args()
    rpm, _, agua, corriente = curva_40mm("agua")
    columnas = [rpm, agua, corriente]
    s = (rpm >= 1300) & (rpm <= 2050)
    print("40 mm: sensibilidad al método, sin verificar el evento en estas curvas")
    for nombre in ("azucar", "glicerina60"):
        r, n, t, corriente = curva_40mm(nombre)
        if not np.array_equal(r, rpm):
            raise ValueError("Las consignas deben coincidir entre las tres curvas")
        columnas.extend([t, corriente])
        escala = (t[s] @ agua[s]) / (agua[s] @ agua[s])
        pendiente, ordenada = np.polyfit(n[s], t[s], 1)
        print(f"{nombre}: factor {escala:.3f}, par final {t[-1]:.3f} mN m, "
              f"agua escalada {(T_max/escala-b)/a:.0f} rpm, "
              f"recta propia {(T_max-ordenada)/pendiente:.0f} rpm")
    if args.exportar:
        np.savetxt(Path(__file__).with_name("cargas_40mm.dat"), np.column_stack(columnas),
                   fmt=["%d"] + ["%.5f", "%.1f"]*3, comments="",
                   header="rpm T_agua I_agua T_azucar I_azucar T_glicerina I_glicerina")
