#!/usr/bin/env python3
"""Resume o CSV do apply_yaw_correction por fase de comando.

Para cada trecho de comando constante: giro comandado, giro medido pela IMU (sem bias),
correção média, quanto ficou saturada e o erro de rumo acumulado (graus).
"""
import csv
import statistics as st
import sys

LIMITE = float(sys.argv[2]) if len(sys.argv) > 2 else 0.08
f = lambda v: float(v) if v not in ('', None) else None
linhas = list(csv.DictReader(open(sys.argv[1])))
falha = next((l['fault'] for l in linhas if l.get('fault')), '')
blocos = []
for l in linhas:
    chave = (f(l['cmd_linear_m_s']), f(l['cmd_yaw_rad_s']))
    if not blocos or blocos[-1][0] != chave:
        blocos.append((chave, []))
    blocos[-1][1].append(l)

ganho = linhas[-1]['yaw_gain'] if linhas else '?'
print(f'ganho={ganho} falha={falha or "nenhuma"}')
print(f'{"linear":>6s} {"giro_cmd":>8s} {"dur_s":>5s} {"giro_imu":>8s} {"correção":>8s} '
      f'{"saturada":>8s} {"erro_rumo":>9s}')
for (lin, ang), ls in blocos:
    ativos = [l for l in ls if l['state'] == 'active' and f(l['imu_yaw_rad_s']) is not None
              and f(l['bias_rad_s']) is not None]
    if lin == 0 and ang == 0 or not ativos:
        continue
    medido = [f(l['imu_yaw_rad_s']) - f(l['bias_rad_s']) for l in ativos]
    delta = [f(l['delta_yaw_rad_s']) for l in ativos]
    erro = 0.0
    for a, b, w in zip(ativos, ativos[1:], medido):
        erro += (w - ang) * (int(b['stamp_ns']) - int(a['stamp_ns'])) * 1e-9
    dur = (int(ativos[-1]['stamp_ns']) - int(ativos[0]['stamp_ns'])) * 1e-9
    sat = sum(abs(d) >= LIMITE - 1e-4 for d in delta)
    print(f'{lin:6.2f} {ang:+8.2f} {dur:5.1f} {st.mean(medido):+8.3f} {st.mean(delta):+8.3f} '
          f'{sat:4d}/{len(delta):<3d} {erro * 57.2958:+8.1f}°')
