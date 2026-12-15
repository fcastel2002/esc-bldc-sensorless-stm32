"""Desde simulacion_agitador, ejecutar en MATLAB:
s=desenganche_rampas([],8); writematrix([s.t s.n1 s.n2 s.delta],'../tmp/defensa/barra.csv')
Luego ejecutar este archivo con Python.
"""
import csv
from pathlib import Path

base = Path(__file__).resolve().parent
with (base.parents[1]/'tmp/defensa/barra.csv').open() as f:
    rows = [list(map(float,row)) for row in csv.reader(f)]
# Integrar rpm en grados y comparar mínimos consecutivos de posición.
angle = 0
extrema = []
detail = []
for (t,_,v,_), (u,_,w,_) in zip(rows,rows[1:]):
    if 5 <= t <= 5.15:
        detail.append(((t-5)*1000, v))
    if t >= 5 and v < 0 <= w:
        dt = -v*(u-t)/(w-v)
        extrema.append((t+dt, angle + 3*v*dt))
    angle += 3*(v+w)*(u-t)
t0, start = extrema[0]
t1, end = extrema[-1]
print(len(extrema)-1, 'ciclos', (end-start)/(t1-t0)/6, 'rpm', end-start, 'grados')
for name, data in [('velocidad',detail), ('avance',[(t,p-start) for t,p in extrema])]:
    with (base/'datos'/('capsula_'+name+'.dat')).open('w') as f:
        print('t y', file=f)
        for x,y in data:
            print(f'{x:.5f} {y:.6f}',file=f)
