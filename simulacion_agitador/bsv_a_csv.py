"""Convierte capturas del UNI-T UTD2000CL+ a CSV.

  .bsv  lo guarda el osciloscopio en el pendrive (STORAGE > Wave, carpeta UNIT/Wave);
        memoria completa (64k puntos), sin V/div legible: hay que pasar --vdiv.
  .wf   lo guarda el software de PC (panel virtual, clic derecho > DAT > CH1);
        solo los 800 puntos de pantalla, pero trae su escala en un JSON.

UNI-T no documenta los formatos; esto se dedujo de archivos del UTD2102CL+:

  .wf
    JSON {"CHANNEL_PARAM":[{"SampleRate" (intervalo [ps]), "xScale" [ps/div], "yZero",
          "yScale" [Unit/div], "Depth", ...}], "DISPLAY_PARAM":{"yGrid","yStart","yEnd",...}}
    \\r\\n, 4 x u32 (el ultimo = bytes de datos), 16 B hash, 64 B reservados,
    muestras u16 LE, \\r\\n

  .bsv
    0x00 u32  tamano del archivo
    0x04 16 B hash (no se verifica)
    0x14 u32  tamano descomprimido
    0x18 ...  stream LZO1X
  descomprimido
    0x08 u64  intervalo entre muestras [ps]
    0x18 u64  cantidad de muestras
    0x20 u64  base de tiempo [ps/div]
    0x54 f32  base de tiempo [s/div]
    0x60 u16  divisiones (16 x 8), y codigos de pantalla 28..228 (200 = 8 div)
    0x78 ...  muestras u16 LE del ADC de 8 bits

Verificado con DEFAULT1.bsv a 10 ms/div: 64000 muestras x 2.5 us = 160 ms = 16 div,
o sea que el archivo guarda el ancho completo de la pantalla (el panel virtual
muestra 400 kSa/s). La escala vertical del .bsv (25 codigos/div, 128 = cero) es la
misma que declaran los .wf: yZero 128, yStart..yEnd = 28..228 en 8 div.
--vdiv es el valor de la etiqueta del canal, que ya incluye el factor de punta.

Uso:
  python bsv_a_csv.py E:/UNIT/Wave/DEFAULT1.bsv --vdiv 0.5 --pares-polos 2
  python bsv_a_csv.py "WAVE_DSO_2026-12-06 11-59-36.wf" --pares-polos 2
"""
import argparse
import csv
import json
import math
import struct
from pathlib import Path

CODIGOS_POR_DIV = 25
CODIGO_CENTRO = 128


def lzo1x_decompress(src, ip):
    """LZO1X (port del lzo1x_decompress_safe de Linux)."""
    op = bytearray()

    def lit(n):
        nonlocal ip
        if ip + n > len(src):
            raise ValueError('LZO: entrada truncada')
        op.extend(src[ip:ip + n])
        ip += n

    def match(back, n):
        start = len(op) - back
        if start < 0:
            raise ValueError('LZO: distancia invalida')
        for k in range(n):
            op.append(op[start + k])

    def extlen():
        nonlocal ip
        zeros = 0
        while src[ip] == 0:
            zeros += 1
            ip += 1
        v = zeros * 255 + src[ip]
        ip += 1
        return v

    state = 0
    t = src[ip]
    if t > 17:
        ip += 1
        t -= 17
        lit(t)
        state = t if t < 4 else 4
    while True:
        t = src[ip]
        ip += 1
        if t < 16:
            if state == 0:
                if t == 0:
                    t = extlen() + 15
                lit(t + 3)
                state = 4
                continue
            nxt = t & 3
            if state != 4:
                match(1 + (t >> 2) + (src[ip] << 2), 2)
            else:
                match(1 + 0x800 + (t >> 2) + (src[ip] << 2), 3)
            ip += 1
        elif t >= 64:
            nxt = t & 3
            match(1 + ((t >> 2) & 7) + (src[ip] << 3), (t >> 5) + 1)
            ip += 1
        elif t >= 32:
            n = (t & 31) + 2
            if n == 2:
                n += extlen() + 31
            v = src[ip] | (src[ip + 1] << 8)
            ip += 2
            nxt = v & 3
            match(1 + (v >> 2), n)
        else:
            back = (t & 8) << 11
            n = (t & 7) + 2
            if n == 2:
                n += extlen() + 7
            v = src[ip] | (src[ip + 1] << 8)
            ip += 2
            nxt = v & 3
            back += v >> 2
            if back == 0:
                return bytes(op)
            match(back + 0x4000, n)
        state = nxt
        lit(nxt)


def leer_bsv(path):
    d = Path(path).read_bytes()
    if struct.unpack_from('<I', d, 0)[0] != len(d):
        raise ValueError('no parece un .bsv de UNI-T (tamano no coincide)')
    raw = lzo1x_decompress(d, 0x18)
    if len(raw) != struct.unpack_from('<I', d, 0x14)[0]:
        raise ValueError('tamano descomprimido inesperado')
    dt_ps, n, tdiv_ps = (struct.unpack_from('<Q', raw, off)[0] for off in (0x08, 0x18, 0x20))
    codigos = struct.unpack_from('<%dH' % n, raw, 0x78)
    return {'fs': 1e12 / dt_ps, 'tdiv': tdiv_ps * 1e-12, 'codigos': codigos,
            'cero': CODIGO_CENTRO, 'cod_div': CODIGOS_POR_DIV, 'vdiv': None}


def leer_wf(path):
    d = Path(path).read_bytes()
    fin = d.index(b'}}') + 2
    meta = json.loads(d[:fin])
    ch, disp = meta['CHANNEL_PARAM'][0], meta['DISPLAY_PARAM']
    nbytes = struct.unpack_from('<I', d, fin + 2 + 12)[0]
    inicio = len(d) - nbytes - (2 if d.endswith(b'\r\n') else 0)
    codigos = struct.unpack_from('<%dH' % (nbytes // 2), d, inicio)
    escala = {'mV': 1e-3, 'V': 1.0}[ch['Unit']]
    return {'fs': 1e12 / float(ch['SampleRate']), 'tdiv': float(ch['xScale']) * 1e-12,
            'codigos': codigos, 'cero': int(ch['yZero']),
            'cod_div': (int(disp['yEnd']) - int(disp['yStart'])) / int(disp['yGrid']),
            'vdiv': float(ch['yScale']) * escala}


def leer(path):
    return leer_wf(path) if Path(path).suffix.lower() == '.wf' else leer_bsv(path)


def media_movil(x, w):
    acc, out = 0, []
    for i, v in enumerate(x):
        acc += v
        if i >= w:
            acc -= x[i - w]
        out.append(acc / min(i + 1, w))
    return out[w // 2:] + [out[-1]] * (w // 2)


def mediana5(x):
    """Quita picos de ruido de una o dos muestras."""
    return list(x[:2]) + [sorted(x[i - 2:i + 3])[2] for i in range(2, len(x) - 2)] + list(x[-2:])


def analizar(fs, codigos):
    """Frecuencia electrica, pico a pico y media de |v| en la ventana de 60..120 grados
    de cada semiciclo (lo que ve la conmutacion de 6 pasos), todo en codigos."""
    y = media_movil(mediana5(codigos), max(1, int(fs * 40e-6)))
    medio = (max(y) + min(y)) / 2
    histeresis = (max(y) - min(y)) * 0.1
    cruces, lado = [], 0  # cruces por el nivel medio, alternando subida y bajada
    for i in range(1, len(y)):
        nuevo = 1 if y[i] > medio + histeresis else -1 if y[i] < medio - histeresis else lado
        if lado and nuevo != lado:
            j = i
            while (y[j - 1] - medio) * (y[j] - medio) > 0:  # vuelve al cruce real
                j -= 1
            paso = y[j] - y[j - 1]
            cruces.append(j - 1 + ((medio - y[j - 1]) / paso if paso else 0))
        lado = nuevo
    if len(cruces) < 3:
        return None
    semiperiodo = (cruces[-1] - cruces[0]) / (len(cruces) - 1) / fs
    tramo = y[int(cruces[0]):int(cruces[-1])]
    medias60 = []
    for a, b in zip(cruces, cruces[1:]):
        n = b - a
        ventana = y[int(a + n / 3):int(a + 2 * n / 3)]
        medias60.append(sum(abs(v - medio) for v in ventana) / len(ventana))
    return {'ciclos': (len(cruces) - 1) / 2, 'f_e': 1 / (2 * semiperiodo),
            'pp_cod': max(tramo) - min(tramo), 'media60_cod': sum(medias60) / len(medias60)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('archivo', help='.bsv o .wf')
    ap.add_argument('-o', '--out', help='CSV de salida (por defecto, junto al archivo)')
    ap.add_argument('--vdiv', type=float, help='V/div de la etiqueta del canal [V] (obligatorio en .bsv)')
    ap.add_argument('--pares-polos', type=int, help='para calcular Ke de linea')
    a = ap.parse_args()

    cap = leer(a.archivo)
    fs, codigos, cero, cod_div = cap['fs'], cap['codigos'], cap['cero'], cap['cod_div']
    vdiv = a.vdiv or cap['vdiv']
    out = Path(a.out) if a.out else Path(a.archivo).with_suffix('.csv')
    with out.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'codigo', 'div'] + (['v'] if vdiv else []))
        for i, c in enumerate(codigos):
            div = (c - cero) / cod_div
            fila = [f'{i / fs:.9g}', c, f'{div:.3f}']
            if vdiv:
                fila.append(f'{div * vdiv:.5g}')
            w.writerow(fila)
    print(f'{len(codigos)} muestras a {fs / 1e3:g} kS/s ({len(codigos) / fs * 1e3:g} ms, '
          f"base de tiempo {cap['tdiv'] * 1e3:g} ms/div"
          + (f', {vdiv * 1e3:g} mV/div' if vdiv else '') + f') -> {out}')

    r = analizar(fs, codigos)
    if r is None:
        print('no se encontraron dos ciclos completos para medir la frecuencia')
        return
    pp_div = r['pp_cod'] / cod_div
    print(f"{r['ciclos']:.1f} ciclos: f_e = {r['f_e']:.2f} Hz, pico a pico = {pp_div:.2f} div")
    if vdiv:
        v_pico = pp_div * vdiv / 2
        v_60 = r['media60_cod'] / cod_div * vdiv
        print(f'V_LL: pico = {v_pico:.3f} V, media en 60..120 grados = {v_60:.3f} V')
        if a.pares_polos:
            w_m = 2 * math.pi * r['f_e'] / a.pares_polos
            print(f'w_m = {w_m:.1f} rad/s ({w_m * 60 / (2 * math.pi):.0f} rpm): '
                  f'Ke_LL pico = {v_pico / w_m:.5f}, Ke_LL 60 grados = {v_60 / w_m:.5f} V*s/rad')


if __name__ == '__main__':
    main()
