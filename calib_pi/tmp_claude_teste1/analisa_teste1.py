#!/usr/bin/env python3
"""Resume o teste 1: regime, tempo até 90% e sobressinal por fase e roda."""
import csv
import statistics as st
import sys

linhas = list(csv.DictReader(open(sys.argv[1])))
fases = []
for l in linhas:
    if not fases or fases[-1][0] != l['fase']:
        fases.append((l['fase'], []))
    fases[-1][1].append(l)

f = lambda v: float(v) if v not in ('', None) else float('nan')
print(f'{"fase":12s} {"roda":4s} {"ref":>6s} {"regime":>7s} {"%ref":>5s} {"t90%":>5s} '
      f'{"pico":>6s} {"pwm":>5s} {"osc":>5s}')
for nome, ls in fases:
    if not nome.startswith(('frente', 're_')):
        continue
    t0 = f(ls[0]['t'])
    for lado in ('L', 'R'):
        ref = st.median(f(l[f'{lado}_ref']) for l in ls)
        vel = [(f(l['t']) - t0, f(l[f'{lado}_vel'])) for l in ls]
        fim = [v for t, v in vel if t >= vel[-1][0] - 2.0]
        regime = st.mean(fim)
        t90 = next((t for t, v in vel if ref and v / ref >= 0.9), float('nan'))
        pico = max((v * (1 if ref > 0 else -1) for _, v in vel), default=float('nan'))
        pwm = st.mean(f(l[f'{lado}_pwm']) for l in ls if f(l['t']) - t0 >= vel[-1][0] - 2.0)
        osc = st.pstdev(fim)
        print(f'{nome:12s} {lado:4s} {ref:+6.2f} {regime:+7.2f} {100 * regime / ref:5.0f} '
              f'{t90:5.2f} {pico:6.2f} {pwm:5.0f} {osc:5.2f}')
